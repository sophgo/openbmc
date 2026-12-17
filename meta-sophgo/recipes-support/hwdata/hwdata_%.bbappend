# Split pci.ids into its own minimal subpackage.
#
# The full hwdata package (~8.7MB unpacked: oui.txt, iab.txt, usb.ids,
# pnp.ids, hwdb udev files) does not fit the ast2600-sophgo flash
# rootfs. The PCIe inventory service needs only pci.ids.
PACKAGES =+ "${PN}-pci"
FILES:${PN}-pci = "${datadir}/hwdata/pci.ids"
RDEPENDS:${PN}-pci = ""
# Preserve the base package contract for consumers expecting pci.ids in
# hwdata; the inventory service installs only hwdata-pci.
RDEPENDS:${PN}:append = " ${PN}-pci"
SUMMARY:${PN}-pci = "PCI ID database (hwdata pci.ids only)"
DESCRIPTION:${PN}-pci = "Minimal hwdata subpackage containing only pci.ids, \
for consumers that do not need USB/OUI/IAB databases or udev hwdb files on \
flash-size-constrained BMC images."

# The pinned hwdata 0.366 lacks Sophgo 0x1f1c. Keep the base database intact
# and add one small local entry, as this layer owns the Sophgo vendor name.
do_install:append() {
    if ! grep -q '^1f1c[[:space:]]' "${D}${datadir}/hwdata/pci.ids"; then
        printf '1f1c  Sophgo\n' >> "${D}${datadir}/hwdata/pci.ids"
    fi
}
