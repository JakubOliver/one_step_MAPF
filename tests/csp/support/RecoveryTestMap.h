#ifndef MAPF_RECOVERY_TEST_MAP_H
#define MAPF_RECOVERY_TEST_MAP_H

#include "model/Map.h"

inline Map recoveryCycleMap() {
    return Map{.type = "test", .height = 5, .width = 5, .map = {
        {{0, 0}, true}, {{1, 0}, true}, {{2, 0}, true}, {{3, 0}, true}, {{4, 0}, true},
        {{0, 1}, true}, {{1, 1}, false}, {{2, 1}, false}, {{3, 1}, false},
        {{4, 1}, true},
        {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, true}, {{3, 2}, false},
        {{4, 2}, false},
        {{0, 3}, true}, {{1, 3}, false}, {{2, 3}, false}, {{3, 3}, false},
        {{4, 3}, true},
        {{0, 4}, true}, {{1, 4}, true}, {{2, 4}, true}, {{3, 4}, true}, {{4, 4}, true}
    }};
}


#endif // MAPF_RECOVERY_TEST_MAP_H
