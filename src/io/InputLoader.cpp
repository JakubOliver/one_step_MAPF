//
// Created by jakub on 10/5/26.
//

#include "io/InputLoader.h"

#include "csv.hpp"
#include <fstream>
#include <limits>

std::pair<Map, std::vector<Scenario>> InputLoader::loadInput(
    const std::string& mapFileName,
    const std::string& scenarioFileName
) {
    return std::make_pair(
        loadMap(mapFileName),
        loadScenarios(scenarioFileName)
    );
}

Map InputLoader::loadMap(const std::string& fileName) {
    // TODO: Check that the file opens and its header is read successfully.
    std::fstream mapFile(fileName);

    std::string typeKey, type;
    std::string heightKey;
    std::size_t height;
    std::string widthKey;
    std::size_t width;
    std::string mapKey;

    mapFile >> typeKey >> type;
    mapFile >> heightKey >> height;
    mapFile >> widthKey >> width;
    mapFile >> mapKey;
    mapFile.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    std::map<AgentCord, bool> mapData;
    std::string line;
    std::size_t row = 0;
    while (row < height && getline(mapFile, line)) {
        for (
            std::size_t column = 0;
            column < width && column < line.length();
            column++
        ) {
            char c = line[column];

            //TODO: somewhere I fould that to some degree W is also walkable, needs to be checked
            if (c == 'T' or c == '@' or c == 'O' or c == 'W') {
                mapData[AgentCord{column, row}] = true;
            } else { // c == '.' or c == 'G' or c == 'S' 
                mapData[AgentCord{column, row}] = false;
            }
        }

        row++;
    }

    return {
        .type = type,
        .height = height,
        .width = width,
        .map = std::move(mapData)
    };
}

std::vector<Scenario> InputLoader::loadScenarios(const std::string& fileName) {
    csv::CSVFormat format;
    format.delimiter('\t');
    format.header_row(-1);

    csv::CSVReader reader(fileName, format);
    std::vector<Scenario> scenarios;

    bool headerProcessed = false;

    for (auto& row : reader) {
        if (!headerProcessed) {
            headerProcessed = true;
            continue;
        }

        scenarios.push_back({
            .bucket = row[0].get<std::size_t>(),
            .map = row[1].get<std::string>(),
            .width = row[2].get<std::size_t>(),
            .height = row[3].get<std::size_t>(),
            .startX = row[4].get<std::size_t>(),
            .startY = row[5].get<std::size_t>(),
            .goalX = row[6].get<std::size_t>(),
            .goalY = row[7].get<std::size_t>(),
            .optimalDistance = row[8].get<double>()
        });
    }

    return scenarios;
}
