SUMMARY = "Publish the PCIe inventory reported by Sophgo firmware"
LICENSE = "CLOSED"

FILESPATH := "${THISDIR}/project/"
SRC_URI = "file://meson.build \
           file://sophgo-pcie-inventory.service \
           file://src \
           "
S = "${WORKDIR}"

inherit meson pkgconfig systemd

DEPENDS = "boost sdbusplus systemd"
RDEPENDS:${PN} += "hwdata-pci"
SYSTEMD_SERVICE:${PN} = "sophgo-pcie-inventory.service"
