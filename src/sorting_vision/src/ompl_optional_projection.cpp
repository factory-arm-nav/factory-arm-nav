#include <ompl/base/spaces/WrapperStateSpace.h>

// OMPL 1.7's wrapper asks for a default projection even when the wrapped space
// has none. Keep the empty result in that case without making a failing lookup.
// A configured projection is still fetched through the original OMPL API.
ompl::base::WrapperProjectionEvaluator::WrapperProjectionEvaluator(const WrapperStateSpace* space)
  : ProjectionEvaluator(space)
  , projection_(space->getSpace()->hasDefaultProjection() ? space->getSpace()->getDefaultProjection()
                                                          : ProjectionEvaluatorPtr{})
{
}
