/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DynamicObj.hpp
 * @brief Abstract base class for reactive geometric objects in the dynamic dependency graph.
 * @ingroup DynamicObjects
 */

#include <stdexcept>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>

namespace GeometryLib {

/**
 * @brief Abstract base class representing a reactive entity within the dynamic geometry framework.
 * @details Serves as the core polymorphic base for all dynamic objects (scalars, vectors, points,
 *          curves, and surfaces). Integrates with @ref DependencyGraph for reactive update propagation.
 *
 *          ### Reactive Lifecycle & Dirty Propagation
 *          - **Existence Flag (@ref exists_):** Indicates whether the geometric entity is currently
 *            mathematically well-defined. If an upstream dependency ceases to exist or produces a
 *            geometric degeneracy (e.g. intersecting parallel lines), dependents mark their own
 *            `exists_` flag as `false` rather than throwing fatal runtime errors.
 *          - **Topological Updates:** When an independent variable changes, calling @ref notifyChanged
 *            triggers an update traversal in topological DAG order over all transitively reachable
 *            dependent objects.
 *          - **Automatic Cleanup:** Upon destruction, the object automatically detaches all incoming
 *            and outgoing dependency edges from the global singleton @ref DependencyGraph.
 *
 * @ingroup DynamicObjects
 */
class GeometryLib_API DynamicObj {
public:
    /**
     * @brief Constructs a dynamic object initialized with an active existence status (`exists = true`).
     */
    DynamicObj() : exists_(true) {}

    /**
     * @brief Virtual destructor that unregisters the object from the global @ref DependencyGraph.
     */
    virtual ~DynamicObj() {
        DependencyGraph::instance().unregister(this);
    }

    /**
     * @brief Checks whether the dynamic object currently exists in a valid geometric state.
     * @return `true` if the object exists and is mathematically valid; `false` otherwise.
     */
    bool exists() const { return exists_; }

    /**
     * @brief Manually sets the existence status of the dynamic object.
     * @param[in] val Desired existence boolean flag.
     */
    void setExists(bool val) { exists_ = val; }

    /**
     * @brief Recomputes the geometric state of this object based on current dependency states.
     * @details Subclasses override this method to pull latest values from upstream dependencies
     *          and re-evaluate geometric formulas, updating internal coordinates and the @ref exists_ flag.
     */
    virtual void update() = 0;

    /**
     * @brief Notifies the dependency graph that this object has changed.
     * @details Triggers an eager topological update traversal over all transitive dependent
     *          objects registered in the @ref DependencyGraph.
     */
    void notifyChanged() {
        DependencyGraph::instance().notifyChange(this);
    }

    /**
     * @brief Validates that a @ref DynamicObj pointer is non-null.
     * @param[in] obj Pointer to validate.
     * @return The original pointer if non-null.
     * @throws std::invalid_argument If `obj` is `nullptr`.
     */
    static DynamicObj* nullValidate(DynamicObj* obj) {
        if (obj == nullptr) {
            throw std::invalid_argument("DynamicObj pointer cannot be null.");
        }
        return obj;
    }

protected:
    bool exists_; ///< Lifecycle existence flag indicating whether the geometry is currently well-defined.
};

// Inline implementation of DependencyGraph::notifyChange (declared in DependencyGraph.hpp)
inline void DependencyGraph::notifyChange(DynamicObj* source) {
    if (source == nullptr) return;
    auto sorted = topologicalSort(source);
    for (DynamicObj* obj : sorted) {
        obj->update();
    }
}

} // namespace GeometryLib
