"""Run from the repository root with Python 3 and a C11 compiler."""
from pathlib import Path
import subprocess
import tempfile

src = Path("Core/Src/main.c").read_text(encoding="utf-8")
start = src.rindex("static uint16_t AQI_Linear(")
end = src.index("static void I2C_Scan", start)
calc = src.index("uint16_t Calculate_AQI(void)\n{")
macro = next(line for line in src.splitlines() if line.startswith("#define MAX("))
code = """
#include <stdint.h>
#include <assert.h>
volatile uint16_t currentPM2_5, currentCO2eq, currentTVOC;
""" + macro + "\n" + src[start:end] + src[calc:src.index("\n}", calc)+2]
code += """
int main(void) {
    const unsigned cases[][4] = {
        {0,0,0,0}, {12,600,200,50}, {0,601,0,51}, {0,0,201,51},
        {0,1000,500,100}, {0,1001,0,101}, {0,0,501,101},
        {0,2001,0,200}, {0,0,1001,200}, {150,0,0,200},
        {0,800,250,75}, {36,600,200,102}
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        currentPM2_5 = cases[i][0];
        currentCO2eq = cases[i][1];
        currentTVOC = cases[i][2];
        assert(Calculate_AQI() == cases[i][3]);
    }
    assert(AQI_PM25(151) == 200);
    assert(AQI_PM25(160) == 200);
    assert(AQI_PM25(300) == 200);
}
"""
with tempfile.TemporaryDirectory() as folder:
    exe = Path(folder) / "score"
    subprocess.run(["cc", "-std=c11", "-O2", "-x", "c", "-", "-o", str(exe)],
                   input=code, text=True, check=True)
    subprocess.run([str(exe)], check=True)
print("12 score checks and 3 saturation checks passed")
