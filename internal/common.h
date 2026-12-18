#pragma once

#include <cstddef>

namespace motor::internal {

inline void copy_name(char (&dst)[16], const char *src) {
    std::size_t i = 0;
    if (src != nullptr) {
        while (i + 1 < sizeof(dst) && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

}
