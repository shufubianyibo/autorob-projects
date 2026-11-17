#include "lab.hpp"
#include <set>
#include <stdexcept>
namespace hunt {
std::map<std::string,Matrix4> World::update(const std::vector<Edge>& incoming) {
    edges.clear();
    for (const auto& edge:incoming) edges.insert_or_assign(edge.child,edge);
    if (edges.empty()) return {};
    std::set<std::string> parents,children;
    for (const auto& [name,edge]:edges) {
        parents.insert(edge.parent); children.insert(edge.child);
    }
    std::string root;
    for (const auto& parent:parents)
        if (!children.count(parent)) root=parent;
    std::map<std::string,Matrix4> result{{root,global}};
    auto pending=edges;
    while (!pending.empty()) {
        bool progress=false;
        for (auto i=pending.begin(); i!=pending.end();) {
            const auto& edge=i->second;
            if (!result.count(edge.parent)) { ++i; continue; }
            result[edge.child]=project3::multiply(result.at(edge.parent),edge.local);
            i=pending.erase(i); progress=true;
        }
        if (!progress) throw std::runtime_error("not one tree");
    }
    return result;
}
}
