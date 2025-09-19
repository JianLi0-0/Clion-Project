#include <iostream>
#include "matplotlibcpp.h"

namespace plt = matplotlibcpp;

const double axis_length = 1.0;
const double lookahead_dit = 1.5;
const double delta_t = 0.01;

struct State{
    double x;
    double y;
    double theta;
    State()=default;
    State(double x, double y, double theta) {
        this->x = x;
        this->y = y;
        this->theta = theta;
    }
};

double distance(const State &p1, const State &p2) {
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return std::sqrt(dx*dx + dy*dy);
}

int findNearestIndex(const State &current_p, const std::vector<State> &path) {
    double min_dist = std::numeric_limits<double>::max();
    int current_i=0, idx=0;
    for (auto &p:path) {
        double dist = distance(current_p, p);
        if (dist<min_dist) {
            min_dist = dist;
            idx = current_i;
        }
        current_i++;
    }
    return idx;
}

int findForwardIndex(const int &cur_idx, const double &forward_len, const std::vector<State> &path) {
    int result_idx=0;
    double len=0;
    for (int i=cur_idx;i<path.size()-2;i++) {
        len += distance(path.at(i), path.at(i+1));
        if (len>forward_len) {
            return i;
        }
    }
    return path.size()-1;
}

double purePursuit(const State& current_state, const std::vector<State>& reference_path) {
    double steer_angle;
    int nearest_idx = findNearestIndex(current_state, reference_path);
    int forward_idx = findForwardIndex(nearest_idx, lookahead_dit, reference_path);
    auto lookahead_state = reference_path.at(forward_idx);
    double ld = distance(current_state, lookahead_state);
    double ey = -std::sin(current_state.theta)*(lookahead_state.x-current_state.x) + std::cos(current_state.theta)*(lookahead_state.y-current_state.y);
    steer_angle = std::atan2(2*axis_length*ey, ld*ld);
    return steer_angle;
}

void generateStraightLine(const State &start, const State &goal, const double &interval, std::vector<State> &path) {
    path.clear();
    double angle = atan2(goal.y-start.y, goal.x-start.x);
    double dist = distance(start, goal);
    int path_size = dist/interval;
    for (int i=0;i<path_size;i++) {
        State new_state;
        new_state.x = interval*i*std::cos(angle);
        new_state.y = interval*i*std::sin(angle);
        new_state.theta = angle;
        path.emplace_back(new_state);
    }
    path.emplace_back(goal);
}

State forwardKinematics(const State &current_state, const double &steer_angle, const double &linear_v) {
    State next_state;

    next_state.x = current_state.x + delta_t*linear_v*std::cos(current_state.theta);
    next_state.y = current_state.y + delta_t*linear_v*std::sin(current_state.theta);
    double w = linear_v*std::tan(steer_angle)/axis_length;
    next_state.theta = current_state.theta + delta_t*w;

    return next_state;
}

int main() {
    State current_state{0.0, 0.5, 0.0};
    double linear_v = 1.0;
    std::vector<State> reference_path;
    generateStraightLine({0.0, 0.0, 0.0}, {10.0,
        0.0, 0.0}, 0.2, reference_path);

    std::vector<State> historical_state;

    while (true) {
        historical_state.emplace_back(current_state);
        std::cout << "current_state: x:" << current_state.x << ", y:" << current_state.y << std::endl;

        if (findNearestIndex(current_state, reference_path) ==
                static_cast<int>(reference_path.size()-1)) {
            break;
        }

        double steer_angle = purePursuit(current_state, reference_path);

        auto next_state = forwardKinematics(current_state, steer_angle, linear_v);

        current_state = next_state;
    }

    std::vector<double> r_x, r_y, h_x, h_y;
    for (auto &s:reference_path) {
        r_x.emplace_back(s.x);
        r_y.emplace_back(s.y);
    }
    for (auto &s:historical_state) {
        h_x.emplace_back(s.x);
        h_y.emplace_back(s.y);
    }

    plt::axis("equal");
    plt::plot(r_x, r_y);
    plt::plot(h_x, h_y);
    plt::show();

    return 0;
}