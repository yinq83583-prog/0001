#include <array>
#include <cstddef>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <algorithm>
#include <iterator>
#include <limits>

#include <libslic3r/SLA/Rotfinder.hpp>

#include <libslic3r/Execution/ExecutionTBB.hpp>

#include <libslic3r/Optimize/BruteforceOptimizer.hpp>

#include "libslic3r/Point.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Execution/Execution.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Optimize/Optimizer.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <libslic3r/Geometry.hpp>

#include <thread>
#include <vector>
#include "libslic3r/Config.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleMeshSlicer.hpp"
#include "libslic3r/ClipperUtils.hpp"

namespace Slic3r { namespace sla {

namespace {

inline const Vec3f DOWN = {0.f, 0.f, -1.f};
constexpr double POINTS_PER_UNIT_AREA = 1.f;

// Get the vertices of a triangle directly in an array of 3 points
std::array<Vec3f, 3> get_triangle_vertices(const TriangleMesh &mesh,
                                           size_t              faceidx)
{
    const auto &face = mesh.its.indices[faceidx];
    return {mesh.its.vertices[face(0)],
            mesh.its.vertices[face(1)],
            mesh.its.vertices[face(2)]};
}

std::array<Vec3f, 3> get_transformed_triangle(const TriangleMesh &mesh,
                                              const Transform3f & tr,
                                              size_t              faceidx)
{
    const auto &tri = get_triangle_vertices(mesh, faceidx);
    return {tr * tri[0], tr * tri[1], tr * tri[2]};
}

template<class T> Vec<3, T> normal(const std::array<Vec<3, T>, 3> &tri)
{
    Vec<3, T> U = tri[1] - tri[0];
    Vec<3, T> V = tri[2] - tri[0];
    return U.cross(V).normalized();
}

template<class T, class AccessFn>
T sum_score(AccessFn &&accessfn, size_t facecount, size_t Nthreads)
{
    T  initv         = 0.;
    auto   mergefn   = [](T a, T b) { return a + b; };
    size_t grainsize = facecount / Nthreads;
    size_t from = 0, to = facecount;

    return execution::reduce(ex_tbb, from, to, initv, mergefn, accessfn, grainsize);
}

// Get area and normal of a triangle
struct Facestats {
    Vec3f  normal;
    double area;

    explicit Facestats(const std::array<Vec3f, 3> &triangle)
    {
        Vec3f U = triangle[1] - triangle[0];
        Vec3f V = triangle[2] - triangle[0];
        Vec3f C = U.cross(V);
        normal = C.normalized();
        area = 0.5 * C.norm();
    }
};

// Try to guess the number of support points needed to support a mesh
double get_misalginment_score(const TriangleMesh &mesh, const Transform3f &tr)
{
    if (mesh.its.vertices.empty()) return std::nan("");

    auto accessfn = [&mesh, &tr](size_t fi) {
        Facestats fc{get_transformed_triangle(mesh, tr, fi)};

        float score = fc.area
                      * (std::abs(fc.normal.dot(Vec3f::UnitX()))
                         + std::abs(fc.normal.dot(Vec3f::UnitY()))
                         + std::abs(fc.normal.dot(Vec3f::UnitZ())));

        // We should score against the alignment with the reference planes
        return scaled<int_fast64_t>(score);
    };

    size_t facecount = mesh.its.indices.size();
    size_t Nthreads  = std::thread::hardware_concurrency();
    double S = unscaled(sum_score<int_fast64_t>(accessfn, facecount, Nthreads));

    return S / facecount;
}

// The score function for a particular face
inline double get_supportedness_score(const Facestats &fc)
{
    // Simply get the angle (acos of dot product) between the face normal and
    // the DOWN vector.
    float cosphi = fc.normal.dot(DOWN);
    float phi = 1.f - std::acos(cosphi) / float(PI);

    // Make the huge slopes more significant than the smaller slopes
    phi = phi * phi * phi;

    // Multiply with the square root of face area of the current face,
    // the area is less important as it grows.
    // This makes many smaller overhangs a bigger impact.
    return std::sqrt(fc.area) * POINTS_PER_UNIT_AREA * phi;
}

// Try to guess the number of support points needed to support a mesh
double get_supportedness_score(const TriangleMesh &mesh, const Transform3f &tr)
{
    if (mesh.its.vertices.empty()) return std::nan("");

    auto accessfn = [&mesh, &tr](size_t fi) {
        Facestats fc{get_transformed_triangle(mesh, tr, fi)};
        return scaled<int_fast64_t>(get_supportedness_score(fc));
    };

    size_t facecount = mesh.its.indices.size();
    size_t Nthreads  = std::thread::hardware_concurrency();
    double S = unscaled(sum_score<int_fast64_t>(accessfn, facecount, Nthreads));

    return S / facecount;
}

// Find transformed mesh ground level without copy and with parallel reduce.
float find_ground_level(const TriangleMesh &mesh,
                         const Transform3f & tr,
                         size_t              threads)
{
    size_t vsize = mesh.its.vertices.size();

    auto minfn = [](float a, float b) { return std::min(a, b); };

    auto accessfn = [&mesh, &tr] (size_t vi) {
        return (tr * mesh.its.vertices[vi]).z();
    };

    auto zmin = std::numeric_limits<float>::max();
    size_t granularity = vsize / threads;
    return execution::reduce(ex_tbb, size_t(0), vsize, zmin, minfn, accessfn, granularity);
}

float get_supportedness_onfloor_score(const TriangleMesh &mesh,
                                      const Transform3f & tr)
{
    if (mesh.its.vertices.empty()) return std::nan("");

    size_t Nthreads = std::thread::hardware_concurrency();

    float zmin = find_ground_level(mesh, tr, Nthreads);
    float zlvl = zmin + 0.1f; // Set up a slight tolerance from z level

    auto accessfn = [&mesh, &tr, zlvl](size_t fi) {
        std::array<Vec3f, 3> tri = get_transformed_triangle(mesh, tr, fi);
        Facestats fc{tri};

        if (tri[0].z() <= zlvl && tri[1].z() <= zlvl && tri[2].z() <= zlvl)
            return -2 * fc.area * POINTS_PER_UNIT_AREA;

        return get_supportedness_score(fc);
    };

    size_t facecount = mesh.its.indices.size();
    double S = unscaled(sum_score<int_fast64_t>(accessfn, facecount, Nthreads));

    return S / facecount;
}

using XYRotation = std::array<double, 2>;

// prepare the rotation transformation
Transform3f to_transform3f(const XYRotation &rot)
{
    Transform3f rt = Transform3f::Identity();
    rt.rotate(Eigen::AngleAxisf(float(rot[1]), Vec3f::UnitY()));
    rt.rotate(Eigen::AngleAxisf(float(rot[0]), Vec3f::UnitX()));

    return rt;
}

XYRotation from_transform3f(const Transform3f &tr)
{
    Vec3d rot3 = Geometry::Transformation{tr.cast<double>()}.get_rotation();
    return {rot3.x(), rot3.y()};
}

inline bool is_on_floor(const SLAPrintObjectConfig &cfg)
{
    auto opt_elevation = cfg.support_object_elevation.getFloat();
    auto opt_padaround = cfg.pad_around_object.getBool();

    return opt_elevation < EPSILON || opt_padaround;
}

// collect the rotations for each face of the convex hull
std::vector<XYRotation> get_chull_rotations(const TriangleMesh &mesh, size_t max_count)
{
    TriangleMesh chull = mesh.convex_hull_3d();
    double chull2d_area = chull.convex_hull().area();
    double area_threshold = chull2d_area / (scaled<double>(1e3) * scaled(1.));

    size_t facecount = chull.its.indices.size();

    struct RotArea { XYRotation rot; double area; };

    auto inputs = reserve_vector<RotArea>(facecount);

    auto rotcmp = [](const RotArea &r1, const RotArea &r2) {
        double xdiff = r1.rot[X] - r2.rot[X], ydiff = r1.rot[Y] - r2.rot[Y];
        return std::abs(xdiff) < EPSILON ? ydiff < 0. : xdiff < 0.;
    };

    auto eqcmp = [](const XYRotation &r1, const XYRotation &r2) {
        double xdiff = r1[X] - r2[X], ydiff = r1[Y] - r2[Y];
        return std::abs(xdiff) < EPSILON  && std::abs(ydiff) < EPSILON;
    };

    for (size_t fi = 0; fi < facecount; ++fi) {
        Facestats fc{get_triangle_vertices(chull, fi)};

        if (fc.area > area_threshold)  {
            auto q = Eigen::Quaternionf{}.FromTwoVectors(fc.normal, DOWN);
            XYRotation rot = from_transform3f(Transform3f::Identity() * q);
            RotArea ra = {rot, fc.area};

            auto it = std::lower_bound(inputs.begin(), inputs.end(), ra, rotcmp);

            if (it == inputs.end() || !eqcmp(it->rot, rot))
                inputs.insert(it, ra);
        }
    }

    inputs.shrink_to_fit();
    if (!max_count) max_count = inputs.size();
    std::sort(inputs.begin(), inputs.end(),
              [](const RotArea &ra, const RotArea &rb) {
                  return ra.area > rb.area;
              });

    auto ret = reserve_vector<XYRotation>(std::min(max_count, inputs.size()));
    for (const RotArea &ra : inputs) ret.emplace_back(ra.rot);

    return ret;
}

// Find the best score from a set of function inputs. Evaluate for every point.
template<size_t N, class Fn, class It, class StopCond>
std::array<double, N> find_min_score(Fn &&fn, It from, It to, StopCond &&stopfn)
{
    std::array<double, N> ret = {};

    double score = std::numeric_limits<double>::max();

    size_t Nthreads = std::thread::hardware_concurrency();
    size_t dist = std::distance(from, to);
    std::vector<double> scores(dist, score);

    execution::for_each(
        ex_tbb, size_t(0), dist, [&stopfn, &scores, &fn, &from](size_t i) {
            if (stopfn()) return;

            scores[i] = fn(*(from + i));
        },
        dist / Nthreads);

    auto it = std::min_element(scores.begin(), scores.end());

    if (it != scores.end())
        ret = *(from + std::distance(scores.begin(), it));

    return ret;
}

} // namespace



template<unsigned MAX_ITER>
struct RotfinderBoilerplate {
    static constexpr unsigned MAX_TRIES = MAX_ITER;

    int status = 0;
    TriangleMesh mesh;
    unsigned max_tries;
    const RotOptimizeParams &params;

    // Assemble the mesh with the correct transformation to be used in rotation
    // optimization.
    static TriangleMesh get_mesh_to_rotate(const ModelObject &mo)
    {
        TriangleMesh mesh = mo.raw_mesh();

        ModelInstance *mi = mo.instances[0];
        auto rotation = Vec3d::Zero();
        auto offset = Vec3d::Zero();
        Transform3d trafo_instance =
            Geometry::assemble_transform(offset, rotation,
                                         mi->get_scaling_factor(),
                                         mi->get_mirror());

        mesh.transform(trafo_instance);

        return mesh;
    }

    RotfinderBoilerplate(const ModelObject &mo, const RotOptimizeParams &p)
        : mesh{get_mesh_to_rotate(mo)}
        , params{p}
        , max_tries(p.accuracy() * MAX_TRIES)
    {

    }

    void statusfn() { params.statuscb()(++status * 100.0 / max_tries); }
    bool stopcond() { return ! params.statuscb()(-1); }
};

Vec2d find_best_misalignment_rotation(const ModelObject &      mo,
                                      const RotOptimizeParams &params)
{
    RotfinderBoilerplate<1000> bp{mo, params};

    // Preparing the optimizer.
    size_t gridsize = std::sqrt(bp.max_tries);
    opt::Optimizer<opt::AlgBruteForce> solver(
        opt::StopCriteria{}.max_iterations(bp.max_tries)
                           .stop_condition([&bp] { return bp.stopcond(); }),
        gridsize
    );

    // We are searching rotations around only two axes x, y. Thus the
    // problem becomes a 2 dimensional optimization task.
    // We can specify the bounds for a dimension in the following way:
    auto bounds = opt::bounds({ {-PI, PI}, {-PI, PI} });

    auto result = solver.to_max().optimize(
        [&bp] (const XYRotation &rot)
        {
            bp.statusfn();
            return get_misalginment_score(bp.mesh, to_transform3f(rot));
        }, opt::initvals({0., 0.}), bounds);

    return {result.optimum[0], result.optimum[1]};
}

Vec2d find_least_supports_rotation(const ModelObject &      mo,
                                   const RotOptimizeParams &params)
{
    RotfinderBoilerplate<1000> bp{mo, params};

    SLAPrintObjectConfig pocfg;
    if (params.print_config())
        pocfg.apply(*params.print_config(), true);

    pocfg.apply(mo.config.get());

    XYRotation rot;

    // Different search methods have to be used depending on the model elevation
    if (is_on_floor(pocfg)) {

        std::vector<XYRotation> inputs = get_chull_rotations(bp.mesh, bp.max_tries);
        bp.max_tries = inputs.size();

        // If the model can be placed on the bed directly, we only need to
        // check the 3D convex hull face rotations.

        auto objfn = [&bp](const XYRotation &rot) {
            bp.statusfn();
            Transform3f tr = to_transform3f(rot);
            return get_supportedness_onfloor_score(bp.mesh, tr);
        };

        rot = find_min_score<2>(objfn, inputs.begin(), inputs.end(), [&bp] {
            return bp.stopcond();
        });

    } else {
        // Preparing the optimizer.
        size_t gridsize = std::sqrt(bp.max_tries); // 2D grid has gridsize^2 calls
        opt::Optimizer<opt::AlgBruteForce> solver(
            opt::StopCriteria{}.max_iterations(bp.max_tries)
                               .stop_condition([&bp] { return bp.stopcond(); }),
            gridsize
        );

        // We are searching rotations around only two axes x, y. Thus the
        // problem becomes a 2 dimensional optimization task.
        // We can specify the bounds for a dimension in the following way:
        auto bounds = opt::bounds({ {-PI, PI}, {-PI, PI} });

        auto result = solver.to_min().optimize(
            [&bp] (const XYRotation &rot)
            {
                bp.statusfn();
                return get_supportedness_score(bp.mesh, to_transform3f(rot));
            }, opt::initvals({0., 0.}), bounds);

        // Save the result
        rot = result.optimum;
    }

    return {rot[0], rot[1]};
}

inline BoundingBoxf3 bounding_box_with_tr(const indexed_triangle_set &its,
                                          const Transform3f &tr)
{
    if (its.vertices.empty())
        return {};

    Vec3f bmin = tr * its.vertices.front(), bmax = tr * its.vertices.front();

    for (const Vec3f &p : its.vertices) {
        Vec3f pp = tr * p;
        bmin = pp.cwiseMin(bmin);
        bmax = pp.cwiseMax(bmax);
    }

    return {bmin.cast<double>(), bmax.cast<double>()};
}

Vec2d find_min_z_height_rotation(const ModelObject &mo,
                                 const RotOptimizeParams &params)
{
    RotfinderBoilerplate<1000> bp{mo, params};

    TriangleMesh chull = bp.mesh.convex_hull_3d();
    auto inputs = reserve_vector<XYRotation>(chull.its.indices.size());
    auto rotcmp = [](const XYRotation &r1, const XYRotation &r2) {
        double xdiff = r1[X] - r2[X], ydiff = r1[Y] - r2[Y];
        return std::abs(xdiff) < EPSILON ? ydiff < 0. : xdiff < 0.;
    };
    auto eqcmp = [](const XYRotation &r1, const XYRotation &r2) {
        double xdiff = r1[X] - r2[X], ydiff = r1[Y] - r2[Y];
        return std::abs(xdiff) < EPSILON  && std::abs(ydiff) < EPSILON;
    };

    for (size_t fi = 0; fi < chull.its.indices.size(); ++fi) {
        Facestats fc{get_triangle_vertices(chull, fi)};

        auto q = Eigen::Quaternionf{}.FromTwoVectors(fc.normal, DOWN);
        XYRotation rot = from_transform3f(Transform3f::Identity() * q);

        auto it = std::lower_bound(inputs.begin(), inputs.end(), rot, rotcmp);

        if (it == inputs.end() || !eqcmp(*it, rot))
            inputs.insert(it, rot);
    }

    inputs.shrink_to_fit();
    bp.max_tries = inputs.size();

    auto objfn = [&bp, &chull](const XYRotation &rot) {
        bp.statusfn();
        Transform3f tr = to_transform3f(rot);
        return bounding_box_with_tr(chull.its, tr).size().z();
    };

    XYRotation rot = find_min_score<2>(objfn, inputs.begin(), inputs.end(), [&bp] {
        return bp.stopcond();
    });

    return {rot[0], rot[1]};
}

OrientationAdvice analyze_orientation_options(const TriangleMesh& mesh,const Transform3d& instance,size_t work_budget)
{
    OrientationAdvice out;
    const auto& its=mesh.its;out.triangles=its.indices.size();
    if(its.indices.empty()||its.vertices.empty()||!instance.matrix().allFinite()||
       std::abs(instance.linear().determinant())<1.e-12)return out;
    if(its.indices.size()>1000000||its.vertices.size()>1000000){out.limited=true;return out;}
    const size_t work=its.indices.size()+its.vertices.size();
    if(!work||work_budget/work<8){out.limited=true;return out;}
    // Transform real selected-instance geometry once. Translation cancels
    // from normal, extent and area comparisons. Mirror changes winding.
    std::vector<Vec3d> vertices;vertices.reserve(its.vertices.size());
    for(const auto& v:its.vertices){
        Vec3d p=instance.linear()*v.cast<double>();
        if(!p.allFinite())return out;vertices.push_back(p);
    }
    struct Face {Vec3d normal;double area;};
    std::vector<Face> faces;faces.reserve(its.indices.size());
    const double winding=instance.linear().determinant()<0.?-1.:1.;
    for(const auto& tri:its.indices){
        for(int k=0;k<3;++k)if(tri[k]<0||size_t(tri[k])>=vertices.size())return out;
        Vec3d cross=(vertices[size_t(tri[1])]-vertices[size_t(tri[0])]).cross(vertices[size_t(tri[2])]-vertices[size_t(tri[0])]);
        const double norm=cross.norm();if(!std::isfinite(norm))return out;
        if(norm<1.e-12){++out.degenerate;continue;}
        faces.push_back({(winding/norm)*cross,norm*.5});
    }
    if(faces.empty())return out;
    auto evaluate=[&](const Vec3d& axis,double angle){
        OrientationOption o;o.axis=axis;o.radians=angle;
        const Eigen::AngleAxisd rotate(angle,axis);const Matrix3d r=rotate.toRotationMatrix();
        Vec3d lo=Vec3d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
        for(const auto& p:vertices){const Vec3d q=r*p;lo=lo.cwiseMin(q);hi=hi.cwiseMax(q);}
        const auto ext=hi-lo;o.height_mm=ext.z();o.xy_box_area_mm2=ext.x()*ext.y();
        const Vec3d up=r.transpose()*Vec3d::UnitZ();
        constexpr double threshold=.7071067811865476;
        for(const auto& face:faces)if(face.normal.dot(up)<-threshold-1.e-10)o.downward_area_mm2+=face.area;
        return o;
    };
    std::vector<OrientationOption> scores;
    const size_t max_candidates=work_budget/work;
    // Always include the current pose and a real explicit 30 degree X tilt.
    scores.push_back(evaluate(Vec3d::UnitX(),0.));
    scores.push_back(evaluate(Vec3d::UnitX(),PI/6.));out.options[4]=scores.back();
    int azimuth=12,step=15;
    if(max_candidates<146){azimuth=8;step=30;out.coarse=true;}
    if(max_candidates<42){azimuth=4;step=45;out.coarse=true;}
    if(max_candidates<15){azimuth=4;step=90;out.coarse=true;}
    for(int a=0;a<azimuth&&scores.size()<max_candidates;++a){
        const double phi=2.*PI*double(a)/azimuth;const Vec3d axis(std::cos(phi),std::sin(phi),0.);
        for(int degrees=step;degrees<180&&scores.size()<max_candidates;degrees+=step){
            if(a==0&&degrees==30)continue;
            scores.push_back(evaluate(axis,PI*double(degrees)/180.));
        }
    }
    if(scores.size()<max_candidates)scores.push_back(evaluate(Vec3d::UnitX(),PI));
    out.candidates=scores.size();out.options[0]=scores.front();
    const auto low_height=std::min_element(scores.begin(),scores.end(),[](const auto& a,const auto& b){
        return a.height_mm!=b.height_mm?a.height_mm<b.height_mm:a.downward_area_mm2<b.downward_area_mm2;});
    const auto low_overhang=std::min_element(scores.begin(),scores.end(),[](const auto& a,const auto& b){
        return a.downward_area_mm2!=b.downward_area_mm2?a.downward_area_mm2<b.downward_area_mm2:a.height_mm<b.height_mm;});
    out.options[1]=*low_height;out.options[2]=*low_overhang;
    double maxh=0.,maxa=0.;for(const auto& o:scores){maxh=std::max(maxh,o.height_mm);maxa=std::max(maxa,o.downward_area_mm2);}
    auto cost=[&](const auto& o){return (o.height_mm-low_height->height_mm)/std::max(1.e-9,maxh-low_height->height_mm)+
        (o.downward_area_mm2-low_overhang->downward_area_mm2)/std::max(1.e-9,maxa-low_overhang->downward_area_mm2);};
    out.options[3]=*std::min_element(scores.begin(),scores.end(),[&](const auto& a,const auto& b){
        return cost(a)!=cost(b)?cost(a)<cost(b):std::abs(a.radians)<std::abs(b.radians);});
    out.evaluated=true;return out;
}

bool apply_orientation_option_to_instance(ModelObject& object,size_t instance_index,const OrientationOption& option,
    const Transform3d& expected_before)
{
    if(instance_index>=object.instances.size()||!expected_before.matrix().allFinite()||!option.axis.allFinite()||
       !std::isfinite(option.radians)||std::abs(option.radians)<1.e-10||std::abs(option.radians)>PI+1.e-8||
       std::abs(option.axis.norm()-1.)>1.e-7||!std::isfinite(option.height_mm)||option.height_mm<=0.)return false;
    auto* instance=object.instances[instance_index];
    if(!instance||!instance->get_matrix().matrix().isApprox(expected_before.matrix(),1.e-8))return false;
    const auto original=instance->get_transformation();
    auto rollback=[&](){instance->set_transformation(original);object.invalidate_bounding_box();};
    try{
        instance->rotate(Eigen::AngleAxisd(option.radians,option.axis).toRotationMatrix());
        object.invalidate_bounding_box();
        const auto bounds=object.instance_bounding_box(instance_index);
        const double height=bounds.size().z();
        if(!bounds.min.allFinite()||!bounds.max.allFinite()||!std::isfinite(height)||
           std::abs(height-option.height_mm)>std::max(1.e-4,1.e-6*option.height_mm)){
            rollback();return false;
        }
        object.translate_instance(instance_index,Vec3d(0.,0.,-bounds.min.z()));
        const auto placed=object.instance_bounding_box(instance_index);
        if(!placed.min.allFinite()||std::abs(placed.min.z())>1.e-5||
           std::abs(placed.size().z()-option.height_mm)>std::max(1.e-4,1.e-6*option.height_mm)){
            rollback();return false;
        }
        return true;
    }catch(const std::exception&){rollback();return false;}
}

OrientationSectionAdvice analyze_orientation_sections(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationAdvice& advice,size_t work_budget)
{
    OrientationSectionAdvice report;
    if(!advice.evaluated||mesh.its.indices.empty()||mesh.its.vertices.empty()||
       !instance.matrix().allFinite()||std::abs(instance.linear().determinant())<1.e-12)return report;
    if(mesh.its.indices.size()>1000000||mesh.its.vertices.size()>1000000){report.limited=true;return report;}
    const size_t samples=std::min(size_t(24),work_budget/5/mesh.its.indices.size());
    if(samples<8){report.limited=true;return report;}
    for(const auto& triangle:mesh.its.indices)for(int k=0;k<3;++k)
        if(triangle[k]<0||size_t(triangle[k])>=mesh.its.vertices.size())return report;
    if(its_num_open_edges(mesh.its)!=0){report.open_mesh=true;return report;}
    TriangleMesh physical=mesh;
    Transform3d physical_transform=Transform3d::Identity();physical_transform.linear()=instance.linear();
    // Physical mirror reverses winding; use the same left-handed correction
    // as the native triangle-mesh transform rather than guessing contour signs.
    physical.transform(physical_transform,true);
    const auto& its=physical.its;
    const double mm2_scale=SCALING_FACTOR*SCALING_FACTOR;
    for(size_t index=0;index<advice.options.size();++index){
        const auto& option=advice.options[index];
        if(!option.axis.allFinite()||!std::isfinite(option.radians)||std::abs(option.axis.norm()-1.)>1.e-7)return report;
        const Matrix3d r=Eigen::AngleAxisd(option.radians,option.axis).toRotationMatrix();
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;
        for(const auto& p:its.vertices){
            if(!p.allFinite())return report;
            const double z=(r*p.cast<double>()).z();
            lo=std::min(lo,z);hi=std::max(hi,z);
        }
        if(!std::isfinite(lo)||!std::isfinite(hi)||hi-lo<=1.e-6)return report;
        std::vector<float> levels;levels.reserve(samples);
        for(size_t i=0;i<samples;++i)levels.push_back(float(lo+(double(i)+.5)*(hi-lo)/double(samples)));
        if(std::adjacent_find(levels.begin(),levels.end(),std::greater_equal<float>())!=levels.end())return report;
        MeshSlicingParamsEx params;params.trafo.linear()=r;
        const auto slices=slice_mesh_ex(its,levels,params);
        if(slices.size()!=samples)return report;
        auto& result=report.options[index];
        for(size_t i=0;i<slices.size();++i){
            double area=0.;for(const auto& poly:slices[i])area+=poly.area()*mm2_scale;
            if(!std::isfinite(area)||area<0.)return report;
            result.mean_mm2+=area;
            if(area>result.peak_mm2){result.peak_mm2=area;result.peak_z_mm=double(levels[i])-lo;}
        }
        if(result.peak_mm2<=0.)return report;
        result.mean_mm2/=double(samples);
    }
    report.samples_per_option=samples;
    report.best_option=size_t(std::distance(report.options.begin(),
        std::min_element(report.options.begin(),report.options.end(),[](const auto& a,const auto& b){
            return a.peak_mm2!=b.peak_mm2?a.peak_mm2<b.peak_mm2:a.mean_mm2<b.mean_mm2;
        })));
    report.evaluated=true;return report;
}

OrientationLayerProfile analyze_orientation_layer_profile(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationOption& option,double pitch_mm,size_t work_budget,size_t contour_budget)
{
    OrientationLayerProfile out;
    if(mesh.its.indices.empty()||mesh.its.vertices.empty()||!instance.matrix().allFinite()||
       std::abs(instance.linear().determinant())<1.e-12||!option.axis.allFinite()||
       std::abs(option.axis.norm()-1.)>1.e-7||!std::isfinite(option.radians)||!std::isfinite(pitch_mm)||
       pitch_mm<.01||pitch_mm>1.)return out;
    if(mesh.its.indices.size()>1000000||mesh.its.vertices.size()>1000000){out.limited=true;return out;}
    for(const auto& tri:mesh.its.indices)for(int k=0;k<3;++k)
        if(tri[k]<0||size_t(tri[k])>=mesh.its.vertices.size())return out;
    if(its_num_open_edges(mesh.its)!=0){out.open_mesh=true;return out;}
    TriangleMesh physical=mesh;Transform3d transform=Transform3d::Identity();transform.linear()=instance.linear();
    physical.transform(transform,true);
    const Matrix3d rotation=Eigen::AngleAxisd(option.radians,option.axis).toRotationMatrix();
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    for(const auto& p:physical.its.vertices){if(!p.allFinite())return out;const double z=(rotation*p.cast<double>()).z();lo=std::min(lo,z);hi=std::max(hi,z);}
    const double height=hi-lo;if(!std::isfinite(height)||height<=1.e-6)return out;
    // Avoid creating a spurious microscopic last layer on exact integer pitches.
    const double count=std::ceil(height/pitch_mm-1.e-9);
    if(count<1.||count>12000.||count>double(work_budget/mesh.its.indices.size())){out.limited=true;return out;}
    const size_t n=size_t(count);std::vector<float> levels;levels.reserve(n);
    std::vector<OrientationLayerSection> profile;profile.reserve(n);
    for(size_t i=0;i<n;++i){const double a=double(i)*pitch_mm,b=i+1==n?height:std::min(height,double(i+1)*pitch_mm);
        if(b<=a)return out;const double midpoint=(a+b)*.5;levels.push_back(float(lo+midpoint));profile.push_back({midpoint,b-a,0.});}
    if(std::adjacent_find(levels.begin(),levels.end(),std::greater_equal<float>())!=levels.end())return out;
    MeshSlicingParamsEx params;params.trafo.linear()=rotation;
    const auto sections=slice_mesh_ex(physical.its,levels,params);if(sections.size()!=n)return out;
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    double peak=0.,change=0.,volume=0.;size_t peak_layer=0,change_layer=0;
    for(size_t i=0;i<n;++i){double area=0.;for(const auto& poly:sections[i])area+=poly.area()*area_scale;
        if(!std::isfinite(area)||area<0.)return out;profile[i].area_mm2=area;volume+=area*profile[i].thickness_mm;
        if(area>peak){peak=area;peak_layer=i;}
        if(i){const double delta=std::abs(area-profile[i-1].area_mm2);if(delta>change){change=delta;change_layer=i;}}
    }
    if(peak<=0.||!std::isfinite(volume))return out;
    // Model-only connectivity: compare every current region against the immediate
    // previous physical mid-layer; the first layer is the nominal bed contact.
    // Track conservative input contour work, and discard partial risk findings on limit.
    auto vertices=[](const ExPolygon& poly){size_t total=poly.contour.points.size();for(const auto& hole:poly.holes)total+=hole.points.size();return total;};
    size_t remaining=contour_budget,island_layers=0,island_regions=0,peak_island_layer=0;
    double peak_island=0.,peak_uncovered=0.;bool connectivity_ok=true;
    for(size_t i=1;i<n&&connectivity_ok;++i){
        size_t below_vertices=0;for(const auto& poly:sections[i-1])below_vertices+=vertices(poly);
        for(const auto& region:sections[i]){
            const size_t own=vertices(region);
            if(own>remaining||below_vertices>remaining-own){connectivity_ok=false;break;}
            remaining-=own+below_vertices;
            const double area=region.area()*area_scale;
            double connected=0.;
            if(!sections[i-1].empty())for(const auto& overlap:intersection_ex(region,sections[i-1]))connected+=overlap.area()*area_scale;
            if(!std::isfinite(connected)||connected<0.||connected>area+1.e-5*std::max(1.,area)){connectivity_ok=false;break;}
            profile[i].uncovered_mm2+=std::max(0.,area-connected);
            if(area>0.&&connected<=0.){++profile[i].islands;profile[i].island_mm2+=area;}
        }
        if(profile[i].islands){++island_layers;island_regions+=profile[i].islands;}
        if(profile[i].island_mm2>peak_island){peak_island=profile[i].island_mm2;peak_island_layer=i;}
        peak_uncovered=std::max(peak_uncovered,profile[i].uncovered_mm2);
    }
    if(connectivity_ok){out.connectivity_evaluated=true;out.island_layers=island_layers;out.island_regions=island_regions;
        out.peak_island_layer=peak_island_layer;out.peak_island_mm2=peak_island;out.peak_uncovered_mm2=peak_uncovered;}
    else{out.connectivity_limited=true;for(auto& layer:profile){layer.uncovered_mm2=0.;layer.island_mm2=0.;layer.islands=0;}}
    out.layers=std::move(profile);out.peak_mm2=peak;out.peak_layer=peak_layer;
    out.largest_change_mm2=change;out.largest_change_layer=change_layer;out.volume_mm3=volume;out.evaluated=true;return out;
}

OrientationLayerRiskComparison compare_orientation_layer_risks(const TriangleMesh& mesh,const Transform3d& instance,
    const OrientationAdvice& advice,double pitch_mm,size_t work_budget,size_t contour_budget)
{
    OrientationLayerRiskComparison out;if(!advice.evaluated)return out;
    std::array<OrientationLayerRiskSummary,5> checked;
    // Divide work evenly; every option must meet its full independent geometry budget.
    for(size_t i=0;i<checked.size();++i){
        const auto detail=analyze_orientation_layer_profile(mesh,instance,advice.options[i],pitch_mm,
            work_budget/checked.size(),contour_budget/checked.size());
        if(!detail.evaluated||!detail.connectivity_evaluated){out.limited=detail.limited||detail.connectivity_limited;return out;}
        checked[i]={detail.layers.size(),detail.island_layers,detail.island_regions,detail.peak_island_mm2,detail.peak_uncovered_mm2,detail.peak_mm2};
    }
    // Deliberately lexicographic: prioritize isolated geometry, then uncovered
    // area, finally peak nominal exposure area; do not combine unlike units.
    const auto best=std::min_element(checked.begin(),checked.end(),[](const auto& x,const auto& y){
        if(x.peak_island_mm2!=y.peak_island_mm2)return x.peak_island_mm2<y.peak_island_mm2;
        if(x.island_regions!=y.island_regions)return x.island_regions<y.island_regions;
        if(x.peak_uncovered_mm2!=y.peak_uncovered_mm2)return x.peak_uncovered_mm2<y.peak_uncovered_mm2;
        return x.peak_mm2<y.peak_mm2;
    });
    out.best_option=size_t(std::distance(checked.begin(),best));out.options=checked;out.evaluated=true;return out;
}

}} // namespace Slic3r::sla
