#ifndef MAPF_ARGUMENTS_JSON_H
#define MAPF_ARGUMENTS_JSON_H

#include "io/Arguments.h"

#include <string>
#include <vector>

namespace io::detail {

std::vector<std::string> jsonArguments(const std::string& path);
void exportArguments(const Arguments& args, const std::string& path);

} // namespace io::detail

#endif // MAPF_ARGUMENTS_JSON_H
