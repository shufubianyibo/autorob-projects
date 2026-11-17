#include "lab.hpp"
namespace hunt {
Matrix4 multiply(const Matrix4& parent, const Matrix4& local) {
    Matrix4 result{};
    for (std::size_t c=0; c<4; ++c)
        for (std::size_t r=0; r<4; ++r)
            for (std::size_t k=0; k<4; ++k)
                result[4*c+r] += parent[4*k+r] * local[4*c+k];
    return result;
}
}
