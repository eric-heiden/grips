// Replication helper (not upstream): writes every evaluated path to a text file,
// so that length, curvature and collisions can be recomputed without the authors' metrics.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <ompl/geometric/PathGeometric.h>

#include "base/Trajectory.h"
#include "base/gnode.h"

namespace osrr
{
    typedef ompl::base::SE2StateSpace::StateType SE2;

    inline FILE *&file()
    {
        static FILE *f = nullptr;
        return f;
    }

    inline std::string &planner()
    {
        static std::string name;
        return name;
    }

    // points exactly as the authors' metrics see them
    inline void points(const char *tag, const std::vector<Tpoint> &path)
    {
        if (file() == nullptr)
            return;
        std::fprintf(file(), "# %s %s points %zu\n", planner().c_str(), tag, path.size());
        for (const auto &p : path)
            std::fprintf(file(), "%.5f %.5f\n", p.x, p.y);
    }

    // vertex states, then the same path re-interpolated by the OMPL state space every 0.1 m
    inline void states(const char *tag, ompl::geometric::PathGeometric path)
    {
        if (file() == nullptr)
            return;
        const auto &space = path.getSpaceInformation()->getStateSpace();
        const auto &all = path.getStates();
        std::fprintf(file(), "# %s %s nodes %zu\n", planner().c_str(), tag, all.size());
        for (const auto *s : all)
            std::fprintf(file(), "%.6f %.6f %.6f\n", s->as<SE2>()->getX(), s->as<SE2>()->getY(), s->as<SE2>()->getYaw());
        std::fprintf(file(), "# %s %s fine 0\n", planner().c_str(), tag);
        auto *tmp = space->allocState();
        for (std::size_t i = 0; i + 1 < all.size(); ++i)
        {
            // the POSQ distance() returns only the last integration step, hence the straight-line distance as a lower bound
            const double straight = std::hypot(all[i + 1]->as<SE2>()->getX() - all[i]->as<SE2>()->getX(),
                                               all[i + 1]->as<SE2>()->getY() - all[i]->as<SE2>()->getY());
            const int n = std::max(1, (int) std::ceil(std::max(straight, space->distance(all[i], all[i + 1])) / 0.1));
            for (int k = (i == 0 ? 0 : 1); k <= n; ++k)
            {
                if (k == 0 || k == n)
                    space->copyState(tmp, all[k == 0 ? i : i + 1]);
                else
                    space->interpolate(all[i], all[i + 1], (double) k / n, tmp);
                std::fprintf(file(), "%.6f %.6f %.6f %zu\n", tmp->as<SE2>()->getX(), tmp->as<SE2>()->getY(),
                             tmp->as<SE2>()->getYaw(), i);
            }
        }
        space->freeState(tmp);
    }

    // same for a vector of GNodes; `like` only provides the state space
    inline void nodes(const char *tag, const std::vector<GNode> &path, const ompl::geometric::PathGeometric &like)
    {
        if (file() == nullptr)
            return;
        ompl::geometric::PathGeometric g(like.getSpaceInformation());
        auto *s = like.getSpaceInformation()->allocState();
        for (const auto &n : path)
        {
            s->as<SE2>()->setXY(n.x_r, n.y_r);
            s->as<SE2>()->setYaw(n.theta);
            g.append(s);
        }
        like.getSpaceInformation()->freeState(s);
        states(tag, g);
    }
}
