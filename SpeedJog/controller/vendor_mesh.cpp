// Exact source STL surfaces using FCL, the same collision library as MoveIt.
// Build all BVHs before main; no robot/device access during initialization.
#include "vendor_mesh.hpp"
#include "vendor_mesh_data.hpp"
#include <fcl/fcl.h>
#include <cstring>
#include <vector>
#include <memory>
#include <stdexcept>
#include <array>

extern "C" const unsigned char _binary_vendor_mesh_bin_start[];
namespace jog { namespace {
using Mesh=fcl::BVHModel<fcl::OBBRSSd>;
struct MeshChecker {
    std::vector<std::shared_ptr<fcl::CollisionGeometryd>> shapes;
    fcl::CollisionRequestd request;
    MeshChecker() {
        for(const auto& source:mesh_sources){
            std::vector<fcl::Vector3d> vertices;std::vector<fcl::Triangle> faces;
            vertices.reserve(source.triangles*3);faces.reserve(source.triangles);
            const auto* data=_binary_vendor_mesh_bin_start+source.offset+84;
            for(unsigned i=0;i<source.triangles;++i){
                for(int j=0;j<3;++j){
                    float xyz[3];std::memcpy(xyz,data+i*50+12+j*12,12);
                    if(!std::isfinite(xyz[0])||!std::isfinite(xyz[1])||!std::isfinite(xyz[2]))
                        throw std::runtime_error("Invalid original STL vertex");
                    vertices.emplace_back(xyz[0],xyz[1],xyz[2]);
                }
                faces.emplace_back(i*3,i*3+1,i*3+2);
            }
            auto mesh=std::make_shared<Mesh>();
            mesh->beginModel(faces.size(),vertices.size());mesh->addSubModel(vertices,faces);mesh->endModel();
            mesh->computeLocalAABB();shapes.emplace_back(mesh);
        }
        auto table=std::make_shared<fcl::Boxd>(table_size[0],table_size[1],table_size[2]);
        table->computeLocalAABB();shapes.emplace_back(table);
        auto work=std::make_shared<fcl::Boxd>(work_table_size[0],work_table_size[1],work_table_size[2]);
        work->computeLocalAABB();shapes.emplace_back(work);
        request.num_max_contacts=1;request.enable_contact=false;
        // Populate FCL's dispatch tables before any servo thread starts.
        fcl::CollisionResultd warm;
        const auto identity=fcl::Transform3d::Identity();
        fcl::collide(shapes[0].get(),identity,shapes[0].get(),identity,request,warm);
        if(!warm.isCollision())throw std::runtime_error("STL collision self-test failed");
    }
    bool clear(const Pose* links){
        constexpr unsigned count=sizeof(mesh_sources)/sizeof(mesh_sources[0])+2;
        std::array<fcl::Transform3d,count> transforms;
        std::array<fcl::AABBd,count> bounds;
        unsigned i=0;
        for(const auto& source:mesh_sources){
            fcl::Transform3d tf=fcl::Transform3d::Identity();
            tf.linear()=links[source.link].r;tf.translation()=links[source.link].p;
            transforms[i++]=tf;
        }
        transforms[i]=fcl::Transform3d::Identity();
        transforms[i].translation()=Eigen::Map<const Eigen::Vector3d>(table_position);
        ++i;transforms[i]=fcl::Transform3d::Identity();
        transforms[i].translation()=Eigen::Map<const Eigen::Vector3d>(work_table_position);
        for(unsigned k=0;k<count;++k){
            const auto& local=shapes[k]->aabb_local;
            const auto center=(local.min_+local.max_)*.5;
            const auto half=(local.max_-local.min_)*.5;
            const fcl::Vector3d c=transforms[k]*center;
            const fcl::Vector3d h=transforms[k].linear().cwiseAbs()*half;
            bounds[k]=fcl::AABBd(c-h,c+h);
        }
        for(const auto& pair:mesh_pairs){
            const unsigned a=pair[0],b=pair[1];
            if(!bounds[a].overlap(bounds[b]))continue;
            fcl::CollisionResultd result;
            fcl::collide(shapes[a].get(),transforms[a],shapes[b].get(),transforms[b],request,result);
            if(result.isCollision())return false;
        }
        return true;
    }
};
// BVHs are immutable after construction. Transforms/results are call-local so
// upload validation and the servo thread never share mutable collision state.
MeshChecker checker;
}
bool vendor_mesh_clear(const Pose* links){return checker.clear(links);}
}
