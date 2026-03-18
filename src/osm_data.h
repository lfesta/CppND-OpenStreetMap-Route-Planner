#pragma once

#include <cstddef>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

inline std::optional<std::vector<std::byte>> ReadBinaryFile(const std::string &path)
{
    std::ifstream input{path, std::ios::binary | std::ios::ate};
    if (!input) {
        return std::nullopt;
    }

    const auto size = input.tellg();
    if (size <= 0) {
        return std::nullopt;
    }

    std::vector<std::byte> contents(static_cast<std::size_t>(size));
    input.seekg(0, std::ios::beg);

    if (!input.read(reinterpret_cast<char *>(contents.data()), size)) {
        return std::nullopt;
    }

    return contents;
}
