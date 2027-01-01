#!/usr/bin/env python3
"""Patches applied to the copy of the sources inside the image (never to the repository).

1. QtVisualizer::exec() saves a PNG and returns when GRIPS_OFFSCREEN_PNG is set (no window to close).
2. Every evaluated path is handed to docker/driver/path_dump.hpp (no effect unless a dump file is open).
3. Theta* prints the value of its uninitialised member USE_GRANDPARENT.
4. The replication driver is added as CMake target osrr_bench.
No algorithm, metric or parameter is changed.
"""
import pathlib
import sys

ROOT = pathlib.Path(sys.argv[1])


def replace(name, old, new, count=1):
    path = ROOT / name
    text = path.read_text()
    if text.count(old) != count:
        sys.exit("%s: expected %d x %r, found %d" % (name, count, old, text.count(old)))
    path.write_text(text.replace(old, new))


replace("gui/QtVisualizer.cpp", "    return _app->exec();",
        "    if (const char *png = std::getenv(\"GRIPS_OFFSCREEN_PNG\"))\n"
        "    {\n        savePng(png);\n        return 0;\n    }\n    return _app->exec();")

EVAL = "gui/PathEvaluation.cpp"
replace(EVAL, '#include "Table.hpp"', '#include "Table.hpp"\n#include "docker/driver/path_dump.hpp"')
line = "    std::vector<GNode> trajectory = planner->solutionTrajectory();\n"
replace(EVAL, line, line + "    osrr::planner() = label;\n    const auto osrrPath = planner->geometricPath();\n"
        "    osrr::states(\"Before\", osrrPath);\n    osrr::points(\"Before\", path);\n"
        "    osrr::nodes(\"GRIPSin\", trajectory, osrrPath);\n")
line = "    auto smoothedTrajPoints = PlannerUtils::toSteeredTrajectoryPoints(smoothed);\n"
replace(EVAL, line, line + "    osrr::points(\"GRIPS\", smoothedTrajPoints);\n"
        "    osrr::nodes(\"GRIPS\", smoothed, osrrPath);\n")
for number, call, tag in ((1, "smoothBSpline", "BSpline"), (2, "simplifyMax", "SimplifyMax"),
                          (3, "shortcutPath", "Shortcut"), (4, "anytimePathShortening", "AnytimePS")):
    line = "    auto smoothed%d = planner->%s();\n" % (number, call)
    replace(EVAL, line, line + "    osrr::points(\"%s\", smoothed%d.trajectory);\n" % (tag, number))

ABSTRACT = "planners/AbstractPlanner.hpp"
replace(ABSTRACT, '#include "base/TimedResult.hpp"\n',
        '#include "base/TimedResult.hpp"\n#include "docker/driver/path_dump.hpp"\n')
path_file = ROOT / ABSTRACT
parts = path_file.read_text().split("path.interpolate();")
if len(parts) != 5:
    sys.exit("AbstractPlanner.hpp: expected 4 x path.interpolate()")
merged = parts[0]
for tag, part in zip(("Shortcut", "BSpline", "SimplifyMax", "AnytimePS"), parts[1:]):
    merged += "osrr::states(\"%s\", path);\n        path.interpolate();%s" % (tag, part)
path_file.write_text(merged)

line = "    if (USE_GRANDPARENT)\n"
replace("planners/ThetaStar.cpp", line,
        "    std::cout << \"[osrr] USE_GRANDPARENT byte = \""
        " << (int) *reinterpret_cast<const unsigned char *>(&USE_GRANDPARENT) << std::endl;\n" + line)

with (ROOT / "CMakeLists.txt").open("a") as cmake:
    cmake.write("\nadd_executable(osrr_bench docker/driver/bench_driver.cpp ${ALL_SRC})\n"
                "target_link_libraries(osrr_bench -lompl ${EXTRA_LIB})\n")
