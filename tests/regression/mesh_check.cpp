// Narrow phase for pairs whose bounding boxes cannot certify separation.
// Input consists of two world transforms per sample (row-major 3x4 doubles).
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <fcl/fcl.h>
#include <iostream>

using Model = fcl::BVHModel<fcl::OBBRSSd>;
void load(Model& model, const char* path) {
    Assimp::Importer reader;
    auto scene = reader.ReadFile(path, aiProcess_Triangulate | aiProcess_PreTransformVertices);
    if (!scene || scene->mNumMeshes != 1) throw std::runtime_error("Invalid STL");
    auto mesh = scene->mMeshes[0];
    model.beginModel();
    for (unsigned i = 0; i < mesh->mNumFaces; ++i) {
        auto face = mesh->mFaces[i];
        if (face.mNumIndices != 3) throw std::runtime_error("Invalid triangle");
        fcl::Vector3d vertices[3];
        for (unsigned j = 0; j < 3; ++j) {
            auto v = mesh->mVertices[face.mIndices[j]];
            vertices[j] = fcl::Vector3d(v.x, v.y, v.z);
        }
        model.addTriangle(vertices[0], vertices[1], vertices[2]);
    }
    if (model.endModel() != 0) throw std::runtime_error("BVH build failed");
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    Model a, b;
    load(a, argv[1]);
    load(b, argv[2]);
    double data[24];
    size_t count = 0, hits = 0;
    while (std::cin.read(reinterpret_cast<char*>(data), sizeof(data))) {
        fcl::Transform3d poses[2];
        for (int i = 0; i < 2; ++i) {
            poses[i].setIdentity();
            poses[i].matrix().topRows<3>() =
                Eigen::Map<Eigen::Matrix<double,3,4,Eigen::RowMajor>>(data+12*i);
        }
        fcl::CollisionResultd result;
        fcl::collide(&a, poses[0], &b, poses[1], fcl::CollisionRequestd(), result);
        hits += result.isCollision();
        ++count;
    }
    if (!count || std::cin.gcount()) return 2;
    std::cout << count << " " << hits << std::endl;
}
