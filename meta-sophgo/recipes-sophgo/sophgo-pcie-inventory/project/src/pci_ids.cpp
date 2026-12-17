#include "pcie.hpp"

#include <charconv>
#include <cstdio>
#include <fstream>
#include <string_view>

namespace pcie
{

std::string hexId(uint16_t id)
{
    char text[sizeof("0x0000")];
    std::snprintf(text, sizeof(text), "0x%04x", id);
    return text;
}

void lookupNames(Devices& devices, const char* path)
{
    if (devices.empty())
    {
        return;
    }

    std::map<uint16_t, std::map<uint16_t, std::string>> names;
    std::map<uint16_t, std::string> vendors;
    for (const auto& [address, device] : devices)
    {
        const auto& fn = device.functions.begin()->second;
        names[fn.vendorId].try_emplace(fn.deviceId);
    }

    std::ifstream ids(path);
    auto vendor = names.end();
    std::string line;
    while (std::getline(ids, line))
    {
        if (line.empty() || line.front() == '#')
        {
            continue;
        }
        std::string_view entry(line);
        const bool isDevice = entry.front() == '\t';
        if (isDevice)
        {
            if (vendor == names.end() || entry.starts_with("\t\t"))
            {
                continue;
            }
            entry.remove_prefix(1);
        }
        else
        {
            vendor = names.end();
        }

        uint16_t id;
        if (entry.size() < 7 || entry.substr(4, 2) != "  " ||
            std::from_chars(entry.data(), entry.data() + 4, id, 16).ptr !=
                entry.data() + 4)
        {
            continue;
        }
        if (!isDevice)
        {
            vendor = names.find(id);
            if (vendor != names.end())
            {
                vendors[id] = entry.substr(6);
            }
        }
        else if (auto it = vendor->second.find(id); it != vendor->second.end())
        {
            it->second = entry.substr(6);
        }
    }

    for (auto& [address, device] : devices)
    {
        const auto& fn = device.functions.begin()->second;
        device.manufacturer = vendors[fn.vendorId];
        device.name = names[fn.vendorId][fn.deviceId];
        if (device.name.empty())
        {
            device.name = hexId(fn.deviceId);
        }
    }
}

} // namespace pcie
