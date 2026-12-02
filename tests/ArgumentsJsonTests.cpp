#include "io/Arguments.h"

#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {

class ArgumentsJsonTest : public ::testing::Test {
protected:
    std::filesystem::path directory = std::filesystem::temp_directory_path() /
        ("mapf-arguments-" +
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

    void SetUp() override {
        std::filesystem::create_directories(directory);
    }

    void TearDown() override {
        std::filesystem::remove_all(directory);
    }

    std::optional<util::Arguments> parse(std::vector<std::string> args, bool visualizer = true) {
        std::vector<char*> argv;
        for (auto& arg : args) {
            argv.push_back(arg.data());
        }
        return util::parseArguments(static_cast<int>(argv.size()), argv.data(), visualizer);
    }

    void write(const std::string& contents) {
        std::ofstream(directory / "input.json") << contents;
    }

    std::string read(const std::filesystem::path& path) {
        std::ifstream input(path);
        return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    }
};

TEST_F(ArgumentsJsonTest, ExportsAndReloadsCompleteConfiguration) {
    const auto first = (directory / "first.json").string();
    const auto second = (directory / "second.json").string();
    const auto cli = parse({"MAPF", "map", "scenario", "--algorithm", "CSP", "--fitness", "log",
                            "--memory-size", "3", "--validate", "--export-parameters", first});
    ASSERT_TRUE(cli);
    const auto loaded = parse({"MAPF", "--parameters", first, "--export-parameters", second});
    ASSERT_TRUE(loaded);
    EXPECT_EQ(loaded->map_file, "map");
    EXPECT_EQ(loaded->fitness, "log");
    EXPECT_EQ(loaded->memory_size, 3);
    EXPECT_TRUE(loaded->validate);
    EXPECT_EQ(read(first), read(second));
    EXPECT_FALSE(parse({"MAPF", "--parameters", first, "--export-parameters", first}));
}

TEST_F(ArgumentsJsonTest, RejectsInvalidConfigurationAndMixedSources) {
    const auto file = (directory / "input.json").string();
    for (const auto& contents : {
            "{", "[]", R"({"map":"map"})", R"({"map":"m","scenario":"s","unknown":1})",
            R"({"map":"m","scenario":"s","validate":1})",
            R"({"map":"m","scenario":"s","memory-size":2.5})",
            R"({"map":"m","scenario":"s","memory-size":999999999999})",
            R"({"map":"m","scenario":"s","algorithm":"CSP","memory-size":-1})",
            R"({"map":"m","scenario":"s","visualize":true})"
        }) {
        write(contents);
        EXPECT_FALSE(parse({"MAPF", "--parameters", file}, false)) << contents;
    }
    write(R"({"map":"m","scenario":"s"})");
    EXPECT_FALSE(parse({"MAPF", "--parameters", file, "--algorithm", "CSP"}));
    EXPECT_FALSE(parse({"MAPF", "map", "scenario", "--parameters", file}));
    EXPECT_FALSE(parse({"MAPF", "--parameters", (directory / "missing.json").string()}));
    EXPECT_FALSE(parse({"MAPF", "map", "scenario", "--export-parameters",
                        (directory / "missing" / "file").string()}));
    EXPECT_FALSE(parse({"MAPF", "map", "scenario", "--output", (directory / "same").string(),
                        "--export-parameters", (directory / "same").string()}));
}

} // namespace
