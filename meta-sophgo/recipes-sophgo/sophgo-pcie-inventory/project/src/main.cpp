#include "pcie.hpp"

#include <utility>

#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>

namespace pcie
{
namespace fs = std::filesystem;
using Interface = sdbusplus::asio::dbus_interface;

constexpr char service[] = "xyz.openbmc_project.PCIeInventory";
constexpr char managerPath[] = "/xyz/openbmc_project/pcie";
constexpr char managerInterface[] = "xyz.openbmc_project.PCIeInventory.Manager";
constexpr char inventoryPath[] =
    "/xyz/openbmc_project/inventory/system/chassis/motherboard/pcie/";

std::string generationName(uint8_t generation)
{
    std::string prefix = "xyz.openbmc_project.Inventory.Item.PCIeSlot.Generations.";
    if (generation >= 1 && generation <= 5)
    {
        return prefix + "Gen" + std::to_string(generation);
    }
    return prefix + "Unknown";
}

class Inventory
{
  public:
    Inventory(sdbusplus::asio::object_server& server, const fs::path& directory) :
        server(server), file(directory / "inventory")
    {
        auto manager = server.add_interface(managerPath, managerInterface);
        manager->register_method("Update", [this](const std::vector<uint8_t>& data) {
            auto devices = parseInventory(data);
            save(data);
            publish(devices);
        });
        manager->initialize();
    }

    void restore()
    {
        if (!fs::exists(file))
        {
            return;
        }
        auto size = fs::file_size(file);
        if (size > UINT16_MAX)
        {
            throw std::invalid_argument("PCI inventory file too large");
        }
        std::vector<uint8_t> data(size);
        std::ifstream input(file, std::ios::binary);
        input.exceptions(std::ios::badbit | std::ios::failbit);
        input.read(reinterpret_cast<char*>(data.data()), data.size());
        auto devices = parseInventory(data);
        publish(devices);
    }

  private:
    void save(std::span<const uint8_t> data) const
    {
        // ReadyToBoot does not run again when only the BMC restarts.
        const fs::path temp = file.string() + ".tmp";
        std::ofstream output(temp, std::ios::binary);
        output.exceptions(std::ios::badbit | std::ios::failbit);
        output.write(reinterpret_cast<const char*>(data.data()), data.size());
        output.close();
        fs::rename(temp, file);
    }

    void publish(Devices& devices)
    {
        lookupNames(devices, "/usr/share/hwdata/pci.ids");
        interfaces.clear();
        for (const auto& [address, device] : devices)
        {
            const std::string path = inventoryPath + address;
            auto item = server.add_unique_interface(
                path, "xyz.openbmc_project.Inventory.Item");
            item->register_property("PrettyName", device.name);
            item->register_property("Present", true);
            item->initialize(true);
            interfaces.emplace_back(std::move(item));

            auto pci = server.add_unique_interface(
                path, "xyz.openbmc_project.Inventory.Item.PCIeDevice");
            const auto& first = device.functions.begin()->second;
            const std::string type = device.functions.size() > 1 ?
                                         "MultiFunction" : "SingleFunction";
            pci->register_property("DeviceType", type);
            pci->register_property("Manufacturer", device.manufacturer);
            pci->register_property("GenerationInUse", generationName(first.generation));
            pci->register_property("LanesInUse", static_cast<size_t>(first.lanes));
            for (const auto& [number, fn] : device.functions)
            {
                const auto prefix = "Function" + std::to_string(number);
                pci->register_property(prefix + "VendorId", hexId(fn.vendorId));
                pci->register_property(prefix + "DeviceId", hexId(fn.deviceId));
            }
            pci->initialize(true);
            interfaces.emplace_back(std::move(pci));
        }
    }

    sdbusplus::asio::object_server& server;
    fs::path file;
    std::vector<std::unique_ptr<Interface>> interfaces;
};
} // namespace pcie

int main()
{
    boost::asio::io_context io;
    auto bus = std::make_shared<sdbusplus::asio::connection>(io);
    sdbusplus::asio::object_server server(bus, true);
    server.add_manager("/xyz/openbmc_project/inventory");
    const char* directory = std::getenv("STATE_DIRECTORY");
    pcie::Inventory inventory(server, directory ? directory : "/var/lib/pcie-inventory");
    try
    {
        inventory.restore();
    }
    catch (const std::exception& e)
    {
        std::cerr << "Cannot restore PCIe inventory: " << e.what() << '\n';
    }
    bus->request_name(pcie::service);
    io.run();
}
