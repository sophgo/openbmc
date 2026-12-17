project('sophgo-pcie-inventory', 'cpp', default_options: ['cpp_std=c++20', 'warning_level=3'])

systemd = dependency('systemd')
executable(
    'sophgo-pcie-inventory',
    'src/main.cpp', 'src/pcie.cpp', 'src/pci_ids.cpp',
    dependencies: [dependency('sdbusplus'), dependency('libsystemd')],
    cpp_args: ['-Wno-psabi', '-DBOOST_ASIO_DISABLE_THREADS'],
    install: true,
)
install_data('sophgo-pcie-inventory.service',
             install_dir: systemd.get_variable(pkgconfig: 'systemdsystemunitdir'))
