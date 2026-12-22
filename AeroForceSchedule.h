#pragma once

#include <cstddef>
#include <type_traits>
#include <variant>
#include <vector>

// Non-owning schedule for a wing's force pass. The existing tree owns the
// nodes and still controls geometry, initialisation, recording and drawing.
// Rebuild after structural additions, never after ordinary control deflection.
template<class Section, class Element, class Leaf>
class AeroForceSchedule
{
public:
    void invalidate() noexcept { _dirty = true; }

    template<class Root, class Particle>
    void apply(Root& root, Particle* particle, double dt)
    {
        if (_dirty)
            rebuild(root);

        for (const auto& step : _steps)
        {
            std::visit([&](auto* node)
            {
                using Node = std::remove_pointer_t<decltype(node)>;
                if constexpr (std::is_same_v<Node, Leaf>)
                    node->onApplyForce(particle, dt);
                else
                    node->refreshAggregateOnly();
            }, step);
        }
    }

private:
    using Step = std::variant<Leaf*, Element*, Section*>;
    std::vector<Step> _steps;
    bool _dirty = true;

    template<class Root>
    void rebuild(Root& root)
    {
        _steps.clear();
        for (std::size_t s = 0; s < root.size(); ++s)
        {
            auto* section = root.element(s);
            for (std::size_t e = 0; e < section->size(); ++e)
            {
                auto* element = section->element(e);
                for (std::size_t l = 0; l < element->size(); ++l)
                    _steps.emplace_back(element->element(l));

                // Match the old recursive post-order, including empty groups.
                _steps.emplace_back(element);
            }
            _steps.emplace_back(section);
        }
        _dirty = false;
    }
};
