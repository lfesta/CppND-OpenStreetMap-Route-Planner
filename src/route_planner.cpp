#include "route_planner.h"
#include <algorithm>

RoutePlanner::RoutePlanner(RouteModel &model, float start_x, float start_y, float end_x, float end_y)
    : m_Model(model) {
    start_x *= 0.01;
    start_y *= 0.01;
    end_x *= 0.01;
    end_y *= 0.01;

    start_node = &m_Model.FindClosestNode(start_x, start_y);
    end_node = &m_Model.FindClosestNode(end_x, end_y);
}

float RoutePlanner::CalculateHValue(const RouteModel::Node *node) const
{
    return node->distance(*end_node);
}

void RoutePlanner::AddNeighbors(RouteModel::Node *current_node) {
    current_node->FindNeighbors();

    for (RouteModel::Node *node : current_node->neighbors) {
        node->parent = current_node;
        node->h_value = CalculateHValue(node);
        node->g_value = current_node->g_value + current_node->distance(*node);
        node->visited = true;
        open_list.push_back(node);
    }
}

RouteModel::Node *RoutePlanner::NextNode()
{
    if (open_list.empty()) {
        return nullptr;
    }

    const auto lowest_cost = std::min_element(open_list.begin(), open_list.end(), [](const auto *lhs, const auto *rhs) {
        return (lhs->g_value + lhs->h_value) < (rhs->g_value + rhs->h_value);
    });

    auto *next_node = *lowest_cost;
    open_list.erase(lowest_cost);
    return next_node;
}

std::vector<RouteModel::Node> RoutePlanner::ConstructFinalPath(RouteModel::Node *current_node)
{
    distance = 0.0f;
    std::vector<RouteModel::Node> path_found;

    for (auto *node = current_node; node != nullptr; node = node->parent) {
        path_found.push_back(*node);
        if (node->parent != nullptr) {
            distance += node->distance(*node->parent);
        }
    }

    std::reverse(path_found.begin(), path_found.end());

    distance *= m_Model.MetricScale(); // Multiply the distance by the scale of the map to get meters.
    return path_found;
}

void RoutePlanner::AStarSearch()
{
    open_list.clear();
    distance = 0.0f;

    for (auto &node : m_Model.SNodes()) {
        node.parent = nullptr;
        node.h_value = std::numeric_limits<float>::max();
        node.g_value = 0.0f;
        node.visited = false;
        node.neighbors.clear();
    }

    start_node->parent = nullptr;
    start_node->g_value = 0.0f;
    start_node->h_value = CalculateHValue(start_node);
    start_node->visited = true;
    open_list.push_back(start_node);

    while (!open_list.empty()) {
        RouteModel::Node *current_node = NextNode();
        if (current_node == nullptr) {
            break;
        }

        if (current_node == end_node) {
            m_Model.path = ConstructFinalPath(current_node);
            return;
        }

        AddNeighbors(current_node);
    }

    m_Model.path.clear();
}
