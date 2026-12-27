#!/usr/bin/env python3
"""Check that GNSS timing code and its direct call paths are linked into SRAM."""

import argparse
import re
import subprocess
import sys
from pathlib import Path


RAM_START = 0x20000000
RAM_END = 0x30000000
FLASH_START = 0x10000000
FLASH_END = 0x11000000


def run(command):
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def parse_symbols(nm_output):
    symbols = []
    for line in nm_output.splitlines():
        match = re.match(r"^([0-9a-fA-F]+)\s+(\w)\s+(.+)$", line)
        if match and match.group(2) in "TtWw":
            symbols.append((int(match.group(1), 16) & ~1, match.group(3)))
    return symbols


def require_symbol(symbols, fragment, memory):
    matches = [(address, name) for address, name in symbols if fragment in name]
    exact_matches = [(address, name) for address, name in matches if name == fragment]
    if exact_matches:
        matches = exact_matches
    if not matches:
        raise AssertionError(f"missing linked function containing {fragment!r}")

    for address, name in matches:
        in_expected_memory = RAM_START <= address < RAM_END if memory == "RAM" else \
            FLASH_START <= address < FLASH_END
        if not in_expected_memory:
            raise AssertionError(f"{name} at 0x{address:08x} is not in {memory}")

    return [address for address, _ in matches]


def parse_disassembly(disassembly):
    function_pattern = re.compile(r"^\s*([0-9a-fA-F]+) <(.+)>:$")
    call_pattern = re.compile(r"\bblx?\s+(?:0x)?([0-9a-fA-F]+)\s+<.+>$")
    functions = {}
    current_address = None

    for line in disassembly.splitlines():
        function_match = function_pattern.match(line)
        if function_match:
            current_address = int(function_match.group(1), 16) & ~1
            functions.setdefault(current_address, [])
            continue

        if current_address is None:
            continue

        call_match = call_pattern.search(line)
        if call_match:
            functions[current_address].append(int(call_match.group(1), 16) & ~1)

    return functions


def check_direct_call_paths(symbols, functions, root_fragments):
    pending = []
    for root in root_fragments:
        pending.extend(require_symbol(symbols, root, "RAM"))

    symbol_addresses = {address for address, _ in symbols}
    visited = set()
    while pending:
        address = pending.pop()
        if address in visited:
            continue
        visited.add(address)
        if not RAM_START <= address < RAM_END:
            raise AssertionError(f"direct call target at 0x{address:08x} is not in RAM")

        for target in functions.get(address, []):
            if target not in symbol_addresses:
                continue
            if not RAM_START <= target < RAM_END:
                target_names = [name for candidate, name in symbols if candidate == target]
                raise AssertionError(
                    f"direct dependency {target_names[0] if target_names else hex(target)} "
                    f"at 0x{target:08x} is not in RAM"
                )
            if target in functions:
                pending.append(target)

    return len(visited)


def check_translation_unit_map(map_path):
    lines = map_path.read_text(encoding="utf-8", errors="replace").splitlines()
    required_units = ("gnss_pps.cpp.o", "gnss_navpvt.cpp.o")
    found = {unit: 0 for unit in required_units}
    section_pattern = re.compile(r"^\s*\.text(?:\.[^\s]+)?\s*$")
    input_pattern = re.compile(r"^\s*(0x[0-9a-fA-F]+)\s+(0x[0-9a-fA-F]+)\s+(.+\.o)\s*$")

    for index, line in enumerate(lines):
        if not section_pattern.match(line):
            continue

        for candidate in lines[index + 1:index + 4]:
            match = input_pattern.match(candidate)
            if not match:
                continue
            address = int(match.group(1), 16)
            size = int(match.group(2), 16)
            object_file = match.group(3)
            for unit in required_units:
                if object_file.endswith(unit) and address != 0 and size > 0:
                    found[unit] += 1
                    if not RAM_START <= address < RAM_END:
                        raise AssertionError(f"{object_file} code section at 0x{address:08x} is not in RAM")
            break

    missing = [unit for unit, section_count in found.items() if section_count == 0]
    if missing:
        raise AssertionError(f"map has no linked code sections for: {', '.join(missing)}")

    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=("pico", "pico_w", "pico2", "pico2_w"))
    parser.add_argument("elf", type=Path)
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--objdump", default="arm-none-eabi-objdump")
    args = parser.parse_args()

    if not args.elf.is_file():
        parser.error(f"ELF does not exist: {args.elf}")

    symbols = parse_symbols(run([args.nm, "-C", "--defined-only", str(args.elf)]))
    required_ram = [
        "gnss_navpvt::gnss_init()",
        "gnss_navpvt::process_gnss_navpvt(",
        "gnss_pps::initialize(",
        "DevUBLOXGNSS::getNAVPVT(",
        "SparkFun_UBLOX_GNSS::SfeSerial::init(",
        "SparkFun_UBLOX_GNSS::SfeSerial::available(",
        "SparkFun_UBLOX_GNSS::SfeSerial::readBytes(",
        "time_us_64",
        "isalpha",
        "operator new(",
    ]
    root_fragments = [
        "gnss_navpvt::gnss_init()",
        "gnss_navpvt::process_gnss_navpvt(",
        "gnss_pps::initialize(",
    ]

    required_ram.append("__wrap_memcpy" if args.board in ("pico", "pico_w") else "memcpy")

    if args.board in ("pico2", "pico2_w"):
        required_ram.extend((
            "gnss_pps::core2_gnss_pps_pio_handler()",
            "pio_sm_init",
            "pio_add_program",
            "multicore_launch_core1",
        ))
        root_fragments.append("gnss_pps::core2_gnss_pps_pio_handler()")
    else:
        required_ram.extend((
            "gpio_pps_irq_callback(",
            "gpio_default_irq_handler",
            "gnss_display::rotate_rgb_led()",
            "pimoroni::RGBLED::set_rgb(",
        ))
        root_fragments.extend(("gpio_pps_irq_callback(", "gnss_display::rotate_rgb_led()"))

    for fragment in required_ram:
        require_symbol(symbols, fragment, "RAM")

    require_symbol(symbols, "gnss_display::update(", "flash")
    require_symbol(symbols, "main", "flash")

    functions = parse_disassembly(run([args.objdump, "-dC", str(args.elf)]))
    checked_calls = check_direct_call_paths(symbols, functions, root_fragments)
    map_path = Path(str(args.elf) + ".map")
    if not map_path.is_file():
        parser.error(f"linker map does not exist: {map_path}")
    translation_unit_sections = check_translation_unit_map(map_path)

    print(
        f"{args.board}: RAM placement verified for GNSS modules and {checked_calls} direct-call functions; "
        f"map sections {translation_unit_sections}"
    )
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (AssertionError, OSError, subprocess.CalledProcessError) as error:
        print(error, file=sys.stderr)
        sys.exit(1)