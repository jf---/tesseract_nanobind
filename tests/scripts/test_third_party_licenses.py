"""The wheel carries the licence text of every third-party library it bundles under its own terms.

BLASFEO (BSD-2-Clause) is bundled beside libpiqp by every platform's repair. Its text ships as
package data, `tesseract_robotics/third_party_licenses/<library>/`, so the wheel's own PEP 639
`License-File` fields keep declaring the binding's licence alone (test_license_metadata.py).
"""

from importlib.resources import files

# The first line of BLASFEO's LICENSE.txt, as conda-forge's libblasfeo 0.1.4.3 ships it.
BLASFEO_LICENSE_HEADER = "BLASFEO -- BLAS For Embedded Optimization."
# The clause that makes it BSD-2-Clause and obliges a binary redistribution to carry it.
BINARY_REDISTRIBUTION_CLAUSE = "Redistributions in binary form must reproduce"


def test_the_installed_package_ships_blasfeos_licence() -> None:
    text = (
        files("tesseract_robotics") / "third_party_licenses" / "blasfeo" / "LICENSE.txt"
    ).read_text()

    assert text.startswith(BLASFEO_LICENSE_HEADER)
    assert BINARY_REDISTRIBUTION_CLAUSE in text
