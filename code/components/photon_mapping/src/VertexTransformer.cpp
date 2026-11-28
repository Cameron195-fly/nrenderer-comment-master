// 顶点变换器实现（实验四）
#include "VertexTransformer.hpp"

#include "glm/gtc/matrix_transform.hpp"

namespace PhotonMapping
{
    void VertexTransformer::exec(SharedScene spScene, bool expandMesh) {
        auto& scene = *spScene;

        for (auto& node : scene.nodes) {
            if (node.model >= scene.models.size()) continue;
            const auto& model = scene.models[node.model];

            // 组合 平移 * 缩放 变换矩阵
            Mat4x4 transform{1.f};
            transform = glm::translate(transform, model.translation);
            transform = glm::scale(transform, model.scale);
            const Mat3x3 linear{transform};      // 变换矩阵的线性部分（用于法线）

            // 缩放系数的平均值，用于球体半径
            const auto scale = model.scale;
            const float maxScale = (scale.x + scale.y + scale.z) / 3.f;

            if (node.type == Node::Type::TRIANGLE) {
                if (node.entity >= scene.triangleBuffer.size()) continue;
                auto& triangle = scene.triangleBuffer[node.entity];
                triangle.v1 = Vec3(transform * Vec4{triangle.v1, 1.f});
                triangle.v2 = Vec3(transform * Vec4{triangle.v2, 1.f});
                triangle.v3 = Vec3(transform * Vec4{triangle.v3, 1.f});
                auto normal = linear * triangle.normal;
                if (glm::length(normal) > 1e-8f) triangle.normal = glm::normalize(normal);
            }
            else if (node.type == Node::Type::SPHERE) {
                if (node.entity >= scene.sphereBuffer.size()) continue;
                auto& sphere = scene.sphereBuffer[node.entity];
                sphere.position = Vec3(transform * Vec4{sphere.position, 1.f});
                sphere.radius *= maxScale;
            }
            else if (node.type == Node::Type::PLANE) {
                if (node.entity >= scene.planeBuffer.size()) continue;
                auto& plane = scene.planeBuffer[node.entity];
                plane.position = Vec3(transform * Vec4{plane.position, 1.f});
                plane.normal = glm::normalize(linear * plane.normal);
                plane.u = linear * plane.u;
                plane.v = linear * plane.v;
            }
            else if (node.type == Node::Type::MESH && expandMesh) {
                if (node.entity >= scene.meshBuffer.size()) continue;
                auto& mesh = scene.meshBuffer[node.entity];
                const auto& indices = mesh.positionIndices;
                const auto& positions = mesh.positions;

                // 每三个索引组成一个三角形
                for (size_t k = 0; k + 2 < indices.size(); k += 3) {
                    const Index i1 = indices[k];
                    const Index i2 = indices[k + 1];
                    const Index i3 = indices[k + 2];
                    if (i1 >= positions.size() || i2 >= positions.size() || i3 >= positions.size()) continue;

                    Triangle triangle;
                    triangle.material = mesh.material;
                    triangle.v1 = Vec3(transform * Vec4{positions[i1], 1.f});
                    triangle.v2 = Vec3(transform * Vec4{positions[i2], 1.f});
                    triangle.v3 = Vec3(transform * Vec4{positions[i3], 1.f});

                    auto normal = glm::cross(triangle.v2 - triangle.v1, triangle.v3 - triangle.v1);
                    if (glm::length(normal) < 1e-10f) continue;
                    triangle.normal = glm::normalize(normal);

                    scene.triangleBuffer.push_back(triangle);
                }
            }
        }
    }
}
