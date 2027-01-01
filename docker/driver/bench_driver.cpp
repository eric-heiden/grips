// Replication driver (not upstream): mainBenchmark.cpp for ONE map with arguments and fixed seeds,
// and the loop of mainGripsParameters.cpp for any map seed.
//   osrr_bench bench  <posq|rs|dubins> <corridor50|corridor150|random50> <seed> <out prefix>
//   osrr_bench params <seed> <out csv>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>

#include <ompl/util/RandomNumbers.h>

#include "base/Environment.h"
#include "gui/PathEvaluation.h"
#include "gui/QtVisualizer.h"
#include "metrics/PathLengthMetric.h"
#include "planners/OMPLPlanner.hpp"
#include "planners/ThetaStar.h"
#include "PostSmoothing.h"
#include "path_dump.hpp"

static void saveGrid(const std::string &file)
{
    const Environment &e = *PlannerSettings::environment;
    FILE *f = std::fopen(file.c_str(), "w");
    if (f == nullptr)
        return;
    std::fprintf(f, "%u %u %.6f %.6f %.6f %.6f\n", e.width(), e.height(), e.start().x, e.start().y, e.goal().x, e.goal().y);
    for (unsigned int y = 0; y <= e.height(); ++y)
    {
        for (unsigned int x = 0; x <= e.width(); ++x)
            std::fputc(e.occupiedCell(x, y) ? '1' : '0', f);
        std::fputc('\n', f);
    }
    std::fclose(f);
}

static int bench(const std::string &steer, const std::string &env, unsigned int seed, const std::string &out)
{
    PathEvaluation::initialize();
    if (steer == "posq")
        PlannerSettings::steeringType = Steering::STEER_TYPE_POSQ;
    else if (steer == "rs")
    {
        PlannerSettings::steeringType = Steering::STEER_TYPE_REEDS_SHEPP;
        PlannerSettings::CarTurningRadius = 3.5;
    }
    else
    {
        PlannerSettings::steeringType = Steering::STEER_TYPE_DUBINS;
        PlannerSettings::CarTurningRadius = 1.5;
    }
    PlannerSettings::initializeSteering();
    QtVisualizer::initialize();

    if (env == "corridor50")
        PlannerSettings::environment = Environment::createRandomCorridor(50, 50, 5, 40, seed);
    else if (env == "corridor150")
        PlannerSettings::environment = Environment::createRandomCorridor(150, 150, 6, 300, seed);
    else
        PlannerSettings::environment = Environment::createRandom(50, 50, .05, seed);
    saveGrid(out + ".grid");
    QtVisualizer::visualize(*PlannerSettings::environment, 1);
    osrr::file() = std::fopen((out + ".paths").c_str(), "w");

    int status = 0;
    PathStatisticsAggregator stats;
    Log::instantiateRun();
    const auto t0 = std::chrono::steady_clock::now();
    auto lap = [&t0](const char *name)
    {
        std::cout << "[osrr] " << name << " done at "
                  << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s" << std::endl;
    };
    try
    {
        // warm-up run, as in mainBenchmark.cpp
        RRTPlanner rrtPlanner;
        if (rrtPlanner.run())
        {
            auto p = rrtPlanner.solutionPath();
            auto t = rrtPlanner.solutionTrajectory();
            PostSmoothing::smooth(t, p);
        }
        lap("warm-up");
        stats.add(PathEvaluation::add(new RRTPlanner, "RRT", Qt::red));
        lap("RRT");
        stats.add(PathEvaluation::add(new RRTstarPlanner, "RRT*", QColor(180, 140, 0)));
        lap("RRT*");
        stats.add(PathEvaluation::add(new SORRTstarPlanner, "SORRT*", Qt::darkCyan));
        lap("SORRT*");
        stats.add(PathEvaluation::add(new RRTsharpPlanner, "RRT#", Qt::darkGreen));
        lap("RRT#");
        stats.add(PathEvaluation::add(new PRMPlanner, "PRM", Qt::blue));
        lap("PRM");
        stats.add(PathEvaluation::add(new ThetaStar, "Theta*", Qt::black));
        lap("Theta*");
    }
    catch (const std::exception &e)
    {
        std::cout << "[osrr] EXCEPTION " << e.what() << std::endl;
        status = 3;
    }
    Log::storeRun();
    Log::save(out.substr(out.rfind('/') + 1) + (status == 0 ? ".json" : ".exception.json"),
              out.substr(0, out.rfind('/') + 1));
    if (osrr::file() != nullptr)
        std::fclose(osrr::file());
    return status;
}

static int params(unsigned int seed, const std::string &out)
{
    PlannerSettings::steeringType = Steering::STEER_TYPE_POSQ;
    PlannerSettings::initializeSteering();
    QtVisualizer::initialize();
    PlannerSettings::environment = Environment::createRandomCorridor(50, 50, 3, 30, seed);
    auto *planner = new ThetaStar;
    if (!planner->run())
        return 4;
    const std::vector<GNode> path = planner->solutionTrajectory();
    ompl::msg::setLogLevel(ompl::msg::LogLevel::LOG_NONE);
    FILE *f = std::fopen(out.c_str(), "w");
    if (f == nullptr)
        return 5;
    std::fprintf(f, "seed,eta,gamma,K,length,curvature,nodes,obstacle_mean,obstacle_std,ms,collides\n");
    for (double eta : {0.25, 0.5, 0.75})
        for (double gamma : {0.5, 0.8, 0.95})
            for (unsigned int rounds : {3u, 5u, 10u})
            {
                PlannerSettings::gripsEta = eta;
                PlannerSettings::gripsEtaDiscount = gamma;
                PlannerSettings::gripsGradientDescentRounds = rounds;
                std::vector<GNode> smoothed(path);
                const auto original = PlannerUtils::toSteeredTrajectoryPoints(smoothed);
                const auto t0 = std::chrono::steady_clock::now();
                PostSmoothing::smooth(smoothed, original);
                const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                const auto steered = PlannerUtils::toSteeredTrajectoryPoints(smoothed);
                Trajectory trajectory(steered);
                const auto d = PathEvaluation::computeObstacleDistances(steered);
                std::fprintf(f, "%u,%g,%g,%u,%.4f,%.4f,%zu,%.4f,%.4f,%.2f,%d\n", seed, eta, gamma, rounds,
                             PathLengthMetric::evaluateMetric(&trajectory, 0),
                             CurvatureMetric::evaluateMetric(&trajectory, 0, false), smoothed.size(),
                             stat::mean(d), stat::std(d), ms, (int) PlannerUtils::collides(steered));
            }
    std::fclose(f);
    return 0;
}

int main(int argc, char **argv)
{
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "bench" && argc == 6)
    {
        const auto seed = (unsigned int) std::stoul(argv[4]);
        ompl::RNG::setSeed(seed);
        return bench(argv[2], argv[3], seed, argv[5]);
    }
    if (mode == "params" && argc == 4)
        return params((unsigned int) std::stoul(argv[2]), argv[3]);
    std::cerr << "usage: osrr_bench bench <posq|rs|dubins> <corridor50|corridor150|random50> <seed> <out prefix>\n"
                 "       osrr_bench params <seed> <out csv>" << std::endl;
    return 2;
}
