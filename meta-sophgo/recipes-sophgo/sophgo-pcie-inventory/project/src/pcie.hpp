#pragma once

#include <cstdint>
#include <map>
#include <span>
#include <string>

namespace pcie
{

struct Function
{
    uint16_t vendorId;
    uint16_t deviceId;
    uint8_t generation;
    uint8_t lanes;
};

struct Device
{
    std::map<uint8_t, Function> functions;
    std::string manufacturer;
    std::string name;
};

using Devices = std::map<std::string, Device>;

Devices parseInventory(std::span<const uint8_t> data);
void lookupNames(Devices& devices, const char* path);
std::string hexId(uint16_t id);

} // namespace pcie
