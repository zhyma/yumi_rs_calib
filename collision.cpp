// 用 FCL 逐帧检查本地碰撞几何体，输入位姿均在 world 坐标系。
// Check local FCL geometry at each sampled pose in world coordinates.
#include <fcl/fcl.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
using Geometry = std::shared_ptr<fcl::CollisionGeometryd>;

// 三个边长表示盒子，其余输入为 URDF 网格的三角面。
// Three dimensions specify a box. Meshes are arrays of URDF triangles.
static Geometry geometry(const Array& shape) {
    if (shape.ndim() == 1 && shape.size() == 3)
        return std::make_shared<fcl::Boxd>(shape.at(0), shape.at(1), shape.at(2));
    if (shape.ndim() != 3 || shape.shape(1) != 3 || shape.shape(2) != 3 || !shape.shape(0))
        throw std::invalid_argument("Invalid triangle array");
    auto mesh = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
    mesh->beginModel();
    for (py::ssize_t i = 0; i < shape.shape(0); ++i) {
        const auto* p = shape.data(i, 0, 0);
        mesh->addTriangle(Eigen::Map<const Eigen::Vector3d>(p),
                          Eigen::Map<const Eigen::Vector3d>(p + 3),
                          Eigen::Map<const Eigen::Vector3d>(p + 6));
    }
    if (mesh->endModel() != fcl::BVH_OK)
        throw std::runtime_error("Cannot build collision mesh");
    return mesh;
}

// 只要有一对接触就返回采样序号和两个几何体的编号。
// Return the sample and shape indices on first contact.
static py::object first_contact(const std::vector<Array>& shapes, const Array& poses,
                                const std::vector<std::pair<size_t, size_t>>& pairs) {
    if (poses.ndim() != 4 || size_t(poses.shape(0)) != shapes.size() ||
        poses.shape(2) != 4 || poses.shape(3) != 4)
        throw std::invalid_argument("Invalid array of transforms");
    std::vector<Geometry> models;
    for (const auto& shape : shapes) models.push_back(geometry(shape));
    std::vector<fcl::Transform3d> transforms(models.size());
    for (py::ssize_t k = 0; k < poses.shape(1); ++k) {
        for (size_t i = 0; i < models.size(); ++i)
            transforms[i].matrix() = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(
                poses.data(i, k, 0, 0));
        for (const auto& [a, b] : pairs) {
            fcl::CollisionResultd result;
            fcl::collide(models.at(a).get(), transforms.at(a), models.at(b).get(), transforms.at(b),
                         fcl::CollisionRequestd(), result);
            if (result.isCollision()) return py::make_tuple(k, a, b);
        }
    }
    return py::none();
}

PYBIND11_MODULE(yumi_calib_collision, m) {
    m.def("first_contact", &first_contact, "返回首次接触。 / Return first sampled contact.");
}
