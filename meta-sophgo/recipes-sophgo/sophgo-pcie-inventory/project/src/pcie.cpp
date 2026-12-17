#include "pcie.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <stdexcept>

namespace pcie
{
namespace
{
constexpr uint8_t rootBus = 1;
constexpr uint8_t pciDevice = 2;
constexpr uint8_t endpoint = 3;

uint16_t readLe16(const uint8_t* p)
{
    return p[0] | (p[1] << 8);
}

void addFunction(Devices& devices, const uint8_t* record)
{
    const uint8_t devFn = record[7];
    char id[sizeof("pcie_0000_00_00")];
    std::snprintf(id, sizeof(id), "pcie_%04x_%02x_%02x", readLe16(record + 4),
                  record[6], devFn >> 3);
    devices[id].functions[devFn & 7] = {
        readLe16(record + 9), readLe16(record + 11), record[13], record[14]};
}
} // namespace

Devices parseInventory(std::span<const uint8_t> data)
{
    constexpr std::array<uint8_t, 3> header{'P', 'T', 1};
    if (data.size() > UINT16_MAX || data.size() < header.size() ||
        !std::equal(header.begin(), header.end(), data.begin()))
    {
        throw std::invalid_argument("Invalid PT/v1 header or size");
    }

    Devices devices;
    data = data.subspan(header.size());
    while (!data.empty())
    {
        if (data.size() < 4)
        {
            throw std::invalid_argument("Truncated PCI record");
        }
        const auto type = data[0];
        const auto length = data[1];
        if (length < 4 || length > data.size() ||
            (type == rootBus && length < 7) || (type == pciDevice && length < 16))
        {
            throw std::invalid_argument("Invalid PCI record length");
        }
        if (type == pciDevice && data[8] == endpoint)
        {
            addFunction(devices, data.data());
        }

        // PT/v1 excludes the double-NUL terminated string set from Length.
        auto strings = data.subspan(length);
        auto end = std::search_n(strings.begin(), strings.end(), 2, 0);
        if (end == strings.end())
        {
            throw std::invalid_argument("Unterminated PCI string set");
        }
        data = strings.subspan(end - strings.begin() + 2);
    }
    return devices;
}

} // namespace pcie
