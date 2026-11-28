/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DependencyGraph.hpp
 * @brief Singleton directed acyclic graph (DAG) managing dynamic object dependencies and topological updates.
 * @ingroup DynamicObjects
 */

#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <queue>
#include <algorithm>
#include <stdexcept>
#include <cstddef>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

class DynamicObj;

/**
 * @brief Singleton directed acyclic graph (DAG) managing dynamic object relationships and topological updates.
 * @details Maintains directed dependency edges where each directed edge \f$ A \to B \f$ represents
 *          that object \f$ B \f$ (dependent) depends on object \f$ A \f$ (dependency).
 *
 *          ### Cycle Prevention
 *          Before any directed edge is inserted into the graph, @ref wouldCreateCycle performs a reachability
 *          analysis from \f$ B \f$ to \f$ A \f$. If a path already exists, adding \f$ A \to B \f$ would close a
 *          cycle; in this case, @ref addDependency rejects the insertion and throws a `std::logic_error`.
 *
 *          ### Topological Update Traversal
 *          When an independent source object is modified via @ref notifyChange, the graph:
 *          1. Collects the reachable subgraph of all downstream dependents via BFS.
 *          2. Computes the in-degrees restricted to the reachable subgraph.
 *          3. Executes Kahn's algorithm queue processing to sort dependents in valid topological order.
 *          4. Invokes @ref DynamicObj::update on each dependent in sequence.
 *
 * @ingroup DynamicObjects
 */
class GeometryLib_API DependencyGraph {
public:
    /**
     * @brief Retrieves the global singleton instance of the dependency graph.
     * @return Reference to the singleton @ref DependencyGraph instance.
     */
    static DependencyGraph& instance() {
        static DependencyGraph s_instance;
        return s_instance;
    }

    /**
     * @brief Registers a directed dependency edge where `dependent` relies upon `dependency`.
     * @details If the edge already exists, the call is a no-op.
     * @param[in] dependency The source object whose state is consumed.
     * @param[in] dependent The target object that must update when `dependency` changes.
     * @throws std::invalid_argument If either `dependency` or `dependent` is `nullptr`.
     * @throws std::logic_error If `dependency == dependent` (self-dependency) or if adding the edge would introduce a cycle.
     */
    void addDependency(DynamicObj* dependency, DynamicObj* dependent) {
        validatePointers(dependency, dependent);
        validateNotSelf(dependency, dependent);
        if (hasEdge(dependency, dependent)) return;
        validateNoCycle(dependency, dependent);
        insertEdge(dependency, dependent);
    }

    /**
     * @brief Removes a directed dependency edge between two dynamic objects.
     * @param[in] dependency The source dependency object.
     * @param[in] dependent The target dependent object.
     */
    void removeDependency(DynamicObj* dependency, DynamicObj* dependent) {
        if (dependency == nullptr || dependent == nullptr) return;
        eraseEdge(dependency, dependent);
    }

    /**
     * @brief Completely unregisters an object from the graph, removing all incoming and outgoing edges.
     * @details Typically invoked automatically by @ref DynamicObj::~DynamicObj upon destruction.
     * @param[in] obj Pointer to the dynamic object to unregister.
     */
    void unregister(DynamicObj* obj) {
        if (obj == nullptr) return;
        cleanupDependencies(obj);
        cleanupDependents(obj);
    }

    /**
     * @brief Notifies that a source object has changed, propagating updates in topological order.
     * @param[in] source Pointer to the dynamic object whose state has been modified.
     */
    inline void notifyChange(DynamicObj* source);

    /**
     * @brief Checks whether adding a directed edge `from -> to` would introduce a cycle into the graph.
     * @param[in] from Source dependency object.
     * @param[in] to Target dependent object.
     * @return `true` if adding the edge would produce a cycle or if inputs are invalid/identical.
     */
    bool wouldCreateCycle(DynamicObj* from, DynamicObj* to) const {
        if (from == nullptr || to == nullptr || from == to) return true;
        return isReachable(to, from);
    }

    /**
     * @brief Clears all registered dynamic objects and dependency edges from the graph.
     */
    void clear() {
        _dependents.clear();
        _dependencies.clear();
    }

    /**
     * @brief Retrieves the total number of distinct dynamic objects registered in the graph.
     * @return Total count of unique dynamic objects with at least one dependency relationship.
     */
    std::size_t size() const {
        std::unordered_set<DynamicObj*> uniqueObjs;
        for (const auto& pair : _dependents) uniqueObjs.insert(pair.first);
        for (const auto& pair : _dependencies) uniqueObjs.insert(pair.first);
        return uniqueObjs.size();
    }

    /**
     * @brief Retrieves the direct immediate dependents of a dynamic object.
     * @param[in] obj Pointer to the query object.
     * @return Vector of pointers to direct dependent dynamic objects.
     */
    std::vector<DynamicObj*> getDependents(DynamicObj* obj) const {
        if (obj == nullptr) return {};
        auto it = _dependents.find(obj);
        if (it == _dependents.end()) return {};
        return it->second;
    }

    /**
     * @brief Retrieves all transitively reachable dependents of an object in valid topological order.
     * @param[in] obj Pointer to the source object.
     * @return Vector of transitively dependent dynamic objects ordered topologically.
     */
    std::vector<DynamicObj*> getTransitiveDependents(DynamicObj* obj) const {
        if (obj == nullptr) return {};
        return topologicalSort(obj);
    }

private:
    DependencyGraph() = default;
    ~DependencyGraph() = default;
    DependencyGraph(const DependencyGraph&) = delete;
    DependencyGraph& operator=(const DependencyGraph&) = delete;

    std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependents;   ///< Adjacency list: object -> list of its dependents.
    std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependencies; ///< Reverse adjacency list: object -> list of its dependencies.

    /**
     * @brief Validates that neither pointer is null.
     * @throws std::invalid_argument If either pointer is null.
     */
    void validatePointers(DynamicObj* dep, DynamicObj* dent) const {
        if (dep == nullptr || dent == nullptr) {
            throw std::invalid_argument("DynamicObj pointers cannot be null.");
        }
    }

    /**
     * @brief Validates that dependency and dependent are not the same instance.
     * @throws std::logic_error If dep == dent.
     */
    void validateNotSelf(DynamicObj* dep, DynamicObj* dent) const {
        if (dep == dent) {
            throw std::logic_error("Self-dependency is not allowed.");
        }
    }

    /**
     * @brief Validates that adding the edge will not create a circular dependency.
     * @throws std::logic_error If adding the edge creates a cycle.
     */
    void validateNoCycle(DynamicObj* dep, DynamicObj* dent) const {
        if (wouldCreateCycle(dep, dent)) {
            throw std::logic_error("Adding dependency would create a cycle.");
        }
    }

    /**
     * @brief Tests if a directed edge already exists between dependency and dependent.
     */
    bool hasEdge(DynamicObj* dependency, DynamicObj* dependent) const {
        auto it = _dependents.find(dependency);
        if (it == _dependents.end()) return false;
        return std::find(it->second.begin(), it->second.end(), dependent) != it->second.end();
    }

    /**
     * @brief Inserts a directed edge into forward and reverse adjacency maps.
     */
    void insertEdge(DynamicObj* dependency, DynamicObj* dependent) {
        _dependents[dependency].push_back(dependent);
        _dependencies[dependent].push_back(dependency);
    }

    /**
     * @brief Removes a directed edge from forward and reverse adjacency maps.
     */
    void eraseEdge(DynamicObj* dependency, DynamicObj* dependent) {
        eraseFromMap(_dependents, dependency, dependent);
        eraseFromMap(_dependencies, dependent, dependency);
    }

    /**
     * @brief Erases a specific value from a key's adjacency list in a map.
     */
    void eraseFromMap(std::unordered_map<DynamicObj*, std::vector<DynamicObj*>>& map,
                      DynamicObj* key, DynamicObj* value) {
        auto it = map.find(key);
        if (it == map.end()) return;
        auto& vec = it->second;
        vec.erase(std::remove(vec.begin(), vec.end(), value), vec.end());
        if (vec.empty()) map.erase(it);
    }

    /**
     * @brief Removes all dependency connections where obj is the dependent.
     */
    void cleanupDependencies(DynamicObj* obj) {
        auto it = _dependencies.find(obj);
        if (it == _dependencies.end()) return;
        for (DynamicObj* dep : it->second) {
            eraseFromMap(_dependents, dep, obj);
        }
        _dependencies.erase(it);
    }

    /**
     * @brief Removes all dependent connections where obj is the dependency.
     */
    void cleanupDependents(DynamicObj* obj) {
        auto it = _dependents.find(obj);
        if (it == _dependents.end()) return;
        for (DynamicObj* dent : it->second) {
            eraseFromMap(_dependencies, dent, obj);
        }
        _dependents.erase(it);
    }

    /**
     * @brief Determines whether target is reachable from start via BFS.
     */
    bool isReachable(DynamicObj* start, DynamicObj* target) const {
        if (start == target) return true;
        std::unordered_set<DynamicObj*> visited;
        std::queue<DynamicObj*> q;
        visited.insert(start);
        q.push(start);
        while (!q.empty()) {
            DynamicObj* curr = q.front();
            q.pop();
            if (curr == target) return true;
            auto it = _dependents.find(curr);
            if (it != _dependents.end()) {
                for (DynamicObj* next : it->second) {
                    if (visited.insert(next).second) q.push(next);
                }
            }
        }
        return false;
    }

    /**
     * @brief Gathers all dynamic objects reachable downstream from source.
     */
    std::vector<DynamicObj*> collectReachable(DynamicObj* source) const {
        std::vector<DynamicObj*> reachable;
        std::unordered_set<DynamicObj*> visited;
        std::queue<DynamicObj*> q;
        visited.insert(source);
        q.push(source);
        while (!q.empty()) {
            DynamicObj* curr = q.front();
            q.pop();
            auto it = _dependents.find(curr);
            if (it != _dependents.end()) {
                for (DynamicObj* next : it->second) {
                    if (visited.insert(next).second) {
                        reachable.push_back(next);
                        q.push(next);
                    }
                }
            }
        }
        return reachable;
    }

    /**
     * @brief Computes in-degrees for reachable dynamic objects within the reachable subgraph.
     */
    std::unordered_map<DynamicObj*, int> computeInDegrees(
        const std::vector<DynamicObj*>& reachable,
        const std::unordered_set<DynamicObj*>& reachableSet) const {
        std::unordered_map<DynamicObj*, int> inDegrees;
        for (DynamicObj* obj : reachable) inDegrees[obj] = 0;
        for (DynamicObj* obj : reachable) {
            auto it = _dependencies.find(obj);
            if (it != _dependencies.end()) {
                for (DynamicObj* dep : it->second) {
                    if (reachableSet.count(dep)) inDegrees[obj]++;
                }
            }
        }
        return inDegrees;
    }

    /**
     * @brief Sorts reachable dependents of source in topological order.
     */
    std::vector<DynamicObj*> topologicalSort(DynamicObj* source) const {
        std::vector<DynamicObj*> reachable = collectReachable(source);
        if (reachable.empty()) return {};
        std::unordered_set<DynamicObj*> reachableSet(reachable.begin(), reachable.end());
        auto inDegrees = computeInDegrees(reachable, reachableSet);
        return processKahnQueue(reachable, reachableSet, inDegrees);
    }

    /**
     * @brief Processes Kahn's algorithm queue to extract topological sequence.
     */
    std::vector<DynamicObj*> processKahnQueue(
        const std::vector<DynamicObj*>& reachable,
        const std::unordered_set<DynamicObj*>& reachableSet,
        std::unordered_map<DynamicObj*, int>& inDegrees) const {
        std::queue<DynamicObj*> q;
        for (DynamicObj* obj : reachable) {
            if (inDegrees[obj] == 0) q.push(obj);
        }
        std::vector<DynamicObj*> sorted;
        while (!q.empty()) {
            DynamicObj* curr = q.front();
            q.pop();
            sorted.push_back(curr);
            auto it = _dependents.find(curr);
            if (it != _dependents.end()) {
                for (DynamicObj* next : it->second) {
                    if (reachableSet.count(next)) {
                        if (--inDegrees[next] == 0) q.push(next);
                    }
                }
            }
        }
        return sorted;
    }
};

} // namespace GeometryLib

#include <GeometryLib/dynamic/DynamicObj.hpp>
