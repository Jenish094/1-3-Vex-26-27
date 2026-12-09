import re
import sys
from pathlib import Path
from typing import Match


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "robot_hardware.hpp"


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit("Expected the Doxygen input file path")

    input_path = Path(sys.argv[1])
    content = input_path.read_bytes()
    if input_path.name != "hardware.dox":
        sys.stdout.buffer.write(content)
        return

    text = content.decode("utf-8")
    header = HEADER.read_bytes().decode("utf-8")

    ports_enum = re.search(
        r"enum\s+StandardPorts\s*:\s*pros_standard_port\s*\{(.*?)\};",
        header,
        re.DOTALL,
    )
    if ports_enum is None:
        raise SystemExit(f"Could not find StandardPorts in {HEADER}")

    ports = dict(
        re.findall(
            r"\b([A-Z][A-Z0-9_]*_PORT)\s*=\s*(\d+)\b",
            ports_enum.group(1),
        )
    )

    def replace_port(match: Match[str]) -> str:
        name = match.group(1)
        if name not in ports:
            raise SystemExit(f"Could not find {name} in StandardPorts")
        return ports[name]

    filtered = re.sub(r"\{\{([A-Z][A-Z0-9_]*_PORT)\}\}", replace_port, text)
    sys.stdout.buffer.write(filtered.encode("utf-8"))


if __name__ == "__main__":
    main()
