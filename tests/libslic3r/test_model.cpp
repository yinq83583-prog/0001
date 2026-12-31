#include <catch2/catch_all.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <numeric>
#include <iterator>
#include <utility>
#include <vector>
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleMeshSlicer.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Point.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "libslic3r/MeshRepair.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/LayOnFace.hpp"
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/Measure.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/SLA/OfficialCycleEstimate.hpp"
#include "libslic3r/SLA/VariableScenePreview.hpp"
#include "libslic3r/SLA/VariableWorkspaceState.hpp"
#include "libslic3r/SLA/LaserMachineProfile.hpp"
#include "libslic3r/SLA/VariableWorkStatistics.hpp"
#include "libslic3r/SLA/LaserOriginalHandoff.hpp"
#include "libslic3r/SLA/VariableArcScanDraft.hpp"
#include "libslic3r/SLA/VariableArcFrameDraft.hpp"
#include "libslic3r/SLA/ArcReferenceRecipeDraft.hpp"
#include "libslic3r/SLA/LaserOriginalHandoff.hpp"
#include "libslic3r/SLA/VariableSLAGeometrySnapshot.hpp"
#include <atomic>
#include <map>
#include "libslic3r/SLA/Rotfinder.hpp"
#include "libslic3r/SLA/Hollowing.hpp"
#include "libslic3r/SLA/MeshRepair.hpp"
#include "libslic3r/SLA/IndexedMesh.hpp"
#include "libslic3r/SLA/SupportBrush.hpp"
#include "libslic3r/SLA/SupportTreeBuilder.hpp"
#include "libslic3r/BranchingTree/BranchingTree.hpp"
#include "libslic3r/BranchingTree/PointCloud.hpp"
#include "libslic3r/SLA/BranchingGroundSLA.hpp"
#include "libslic3r/SLA/SupportTreeMesher.hpp"
#include <Eigen/Geometry>
#include <limits>
#include <cstdio>
#include "libslic3r/Format/SL1.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Format/3mf.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/Format/GOO.hpp"
#include "libslic3r/Format/CTB.hpp"
#include "libslic3r/Format/PHZ.hpp"
#include "libslic3r/Format/ArcSlaJob.hpp"
#include "libslic3r/Format/ArcSlaConfig.hpp"
#include <cstring>
#include "libslic3r/GCode/WipeTowerEstimate.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCode/LayerTimeSmooth.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "test_utils.hpp"
#include <miniz.h>
#include <string>
#include <sstream>
#include <locale>
#include <filesystem>
#include <fstream>
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/ObjectID.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/libslic3r.h"

using namespace Slic3r;

TEST_CASE("SLA visible surface alignment uses physical normals of the selected instance", "[Model][SLA]")
{
    Transform3d selected=Transform3d::Identity();
    selected.linear()=Eigen::AngleAxisd(.71,Vec3d(1,2,3).normalized()).toRotationMatrix()*
        Vec3d(-1.7,.63,2.4).asDiagonal();
    selected.translation()=Vec3d(22,13,8);
    const Vec3d original=Vec3d(.4,-.2,.9).normalized();
    const Vec3d world=(selected.linear().inverse().transpose()*original).normalized();
    const auto recovered=lay_on_face_world_normal(world,selected);
    REQUIRE(recovered.has_value());
    CHECK(recovered->isApprox(original,1.e-9));
    const auto rotation=lay_on_face_rotation(*recovered,selected);
    CHECK((rotation.linear()*world).isApprox(-Vec3d::UnitZ(),1.e-9));
    Transform3d no_translation=selected;
    no_translation.translation().setZero();
    const auto same=lay_on_face_world_normal(world,no_translation);
    REQUIRE(same.has_value());
    CHECK(same->isApprox(*recovered,1.e-9));
    Transform3d singular=selected;
    singular.linear().col(2).setZero();
    CHECK_FALSE(lay_on_face_world_normal(world,singular).has_value());
    CHECK_FALSE(lay_on_face_world_normal(Vec3d::Zero(),selected).has_value());
    Vec3d invalid=world;
    invalid.x()=std::numeric_limits<double>::quiet_NaN();
    CHECK_FALSE(lay_on_face_world_normal(invalid,selected).has_value());
}

TEST_CASE("SLA direct surface measurements use actual physical points", "[Model][SLA]")
{
    Transform3d world=Transform3d::Identity();
    world.linear()=Eigen::AngleAxisd(.4,Vec3d::UnitZ()).toRotationMatrix()*Vec3d(-2.,.5,1.7).asDiagonal();
    world.translation()=Vec3d(32.,19.,8.); // includes SLA elevation
    const Vec3d a=world*Vec3d(3.,4.,2.),b=world*Vec3d(6.,8.,2.);
    const auto result=Measure::get_measurement(Measure::SurfaceFeature(a),Measure::SurfaceFeature(b),true);
    REQUIRE((result.distance_strict.has_value() || result.distance_infinite.has_value()));
    const auto& distance=result.distance_strict?*result.distance_strict:*result.distance_infinite;
    CHECK(distance.dist==Catch::Approx(std::sqrt(40.)).margin(1.e-6));
    CHECK((distance.to-distance.from).norm()==Catch::Approx((b-a).norm()).margin(1.e-6));
    REQUIRE(result.distance_xyz.has_value());
    CHECK(result.distance_xyz->norm()==Catch::Approx((b-a).norm()).margin(1.e-6));
}

TEST_CASE("SLA three physical surface points measure true 3D angle", "[Model][SLA]")
{
    auto angle=Measure::sla_three_point_angle_degrees(Vec3d(2.,0.,5.),Vec3d(0.,0.,5.),Vec3d(0.,3.,5.));
    REQUIRE(angle);CHECK(*angle==Catch::Approx(90.).margin(1.e-8));
    angle=Measure::sla_three_point_angle_degrees(Vec3d(2.,0.,0.),Vec3d::Zero(),Vec3d(1.,1.,1.));
    REQUIRE(angle);CHECK(*angle==Catch::Approx(std::acos(1./std::sqrt(3.))*180./std::acos(-1.)).margin(1.e-8));
    angle=Measure::sla_three_point_angle_degrees(Vec3d(1.,0.,0.),Vec3d::Zero(),Vec3d(-1.,0.,0.));
    REQUIRE(angle);CHECK(*angle==Catch::Approx(180.).margin(1.e-8));
    angle=Measure::sla_three_point_angle_degrees(Vec3d(1.,0.,0.),Vec3d::Zero(),Vec3d(2.,0.,0.));
    REQUIRE(angle);CHECK(*angle==Catch::Approx(0.).margin(1.e-8));
    CHECK_FALSE(Measure::sla_three_point_angle_degrees(Vec3d::Zero(),Vec3d::Zero(),Vec3d::UnitY()));
    CHECK_FALSE(Measure::sla_three_point_angle_degrees(Vec3d::UnitX(),Vec3d::Zero(),Vec3d(0,1.e-8,0)));
    CHECK_FALSE(Measure::sla_three_point_angle_degrees(Vec3d::UnitX(),Vec3d::Zero(),Vec3d(0,std::numeric_limits<double>::infinity(),0)));
}

TEST_CASE("SLA three physical points fit a circle in an arbitrary 3D plane", "[Model][SLA]")
{
    const Vec3d center(15.,8.,13.),normal=Vec3d(1.,1.,1.).normalized();
    const Vec3d u=normal.cross(Vec3d::UnitX()).normalized(),v=normal.cross(u).normalized();
    const Vec3d a=center+4.2*u;
    const Vec3d b=center+4.2*(-.5*u+std::sqrt(3.)*.5*v);
    const Vec3d c=center+4.2*(-.5*u-std::sqrt(3.)*.5*v);
    const auto circle=Measure::sla_three_point_circle(a,b,c);
    REQUIRE(circle);
    CHECK((circle->center-center).norm()<1.e-8);
    CHECK(circle->radius==Catch::Approx(4.2).margin(1.e-8));
    CHECK(std::abs(circle->normal.dot(normal))==Catch::Approx(1.).margin(1.e-8));
    const auto reversed=Measure::sla_three_point_circle(c,b,a);REQUIRE(reversed);
    CHECK((reversed->center-center).norm()<1.e-8);
    CHECK(reversed->radius==Catch::Approx(4.2).margin(1.e-8));
    CHECK_FALSE(Measure::sla_three_point_circle(Vec3d::Zero(),Vec3d::UnitX(),2.*Vec3d::UnitX()));
    CHECK_FALSE(Measure::sla_three_point_circle(Vec3d::Zero(),Vec3d::UnitX(),Vec3d(2.,1.e-9,0.)));
    CHECK_FALSE(Measure::sla_three_point_circle(Vec3d::Zero(),Vec3d::Zero(),Vec3d::UnitY()));
    CHECK_FALSE(Measure::sla_three_point_circle(Vec3d::Zero(),Vec3d::UnitX(),Vec3d(0,std::numeric_limits<double>::infinity(),0)));
}
TEST_CASE("SLA precise native horizontal cut conserves transformed volume and invalidates stale geometry edits", "[Model][SLA]")
{
    Model model;
    auto* object=model.add_object();
    object->add_volume(make_cube(10,10,10));
    auto* instance=object->add_instance();
    Transform3d pose=Transform3d::Identity();
    pose.linear()=Vec3d(2.,1.,1.5).asDiagonal();
    pose.translation()=Vec3d(30,20,4);
    instance->set_transformation(Geometry::Transformation(pose));
    object->replace_sla_support_points({sla::SupportPoint(Vec3f(3,4,0),.4f,false)});
    object->sla_drain_holes.emplace_back(Vec3f(5,5,0),Vec3f(0,0,1),.5f,2.f);
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString("v1 1 0 0 0 1000 0 1000 125"));
    object->config.set_key_value("support_crossbrace_suppressions",new ConfigOptionString("v1 1 0 0 0 1000 0 1000"));
    object->config.set_key_value("support_manual_crossbrace_links",new ConfigOptionString("v1 1 0 0 0 0 0 2000 3000 0 0 3000 0 2000 30 70 80"));
    object->config.set_key_value("hollowing_enable",new ConfigOptionBool(true));
    const auto points=object->sla_support_points;
    const auto holes=object->sla_drain_holes;
    const auto cut=sla_precise_horizontal_cut(*object,6.);
    REQUIRE(cut.valid);
    REQUIRE(cut.pieces.size()==2);
    CHECK(cut.original_volume==Catch::Approx(3000.).margin(.02));
    CHECK(cut.pieces_volume==Catch::Approx(3000.).margin(.02));
    std::vector<double> volumes;
    for(const auto* part:cut.pieces) {
        const auto mesh=part->mesh();
        volumes.push_back(std::abs(its_volume(mesh.its)));
        CHECK(its_num_open_edges(mesh.its)==0);
        CHECK(part->sla_support_points.empty());
        CHECK(part->sla_drain_holes.empty());
        CHECK(part->sla_points_status==sla::PointsStatus::NoPoints);
        for(const char* key:{"support_crossbrace_width_overrides","support_crossbrace_suppressions","support_manual_crossbrace_links"}) {
            const auto* opt=part->config.get().option<ConfigOptionString>(key);
            REQUIRE(opt);
            CHECK(opt->value.empty());
        }
        CHECK(part->config.get().option<ConfigOptionBool>("hollowing_enable")->value);
    }
    std::sort(volumes.begin(),volumes.end());
    CHECK(volumes[0]==Catch::Approx(1200.).margin(.02));
    CHECK(volumes[1]==Catch::Approx(1800.).margin(.02));
    CHECK(object->sla_support_points==points);
    CHECK(object->sla_drain_holes==holes);
    CHECK(object->instances.front()->get_matrix().matrix().isApprox(pose.matrix()));
    const Vec3d diagonal=Vec3d(1.,0.,1.).normalized();
    const double middle=(20.+15.)/(2.*std::sqrt(2.));
    const auto inclined=sla_precise_plane_cut(*object,diagonal,middle);
    REQUIRE(inclined.valid);REQUIRE(inclined.pieces.size()==2);
    double low=std::numeric_limits<double>::infinity();
    const auto original_physical=object->mesh();
    for(const auto& v:original_physical.its.vertices)low=std::min(low,diagonal.dot(v.cast<double>()));
    int positive=0,negative=0;
    for(const auto* part:inclined.pieces) {
        const auto mesh=part->mesh();
        CHECK(its_num_open_edges(mesh.its)==0);
        CHECK(std::abs(its_volume(mesh.its))==Catch::Approx(1500.).margin(.05));
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;size_t cap=0;
        for(const auto& v:mesh.its.vertices){
            const double d=diagonal.dot(v.cast<double>())-(low+middle);
            lo=std::min(lo,d);hi=std::max(hi,d);if(std::abs(d)<.005)++cap;
        }
        if(lo>=-.005 && hi>.005)++positive;
        if(hi<=.005 && lo<-.005)++negative;
        CHECK(cap>=3);
        CHECK(part->sla_support_points.empty());CHECK(part->sla_drain_holes.empty());
    }
    CHECK(positive==1);CHECK(negative==1);
    const auto vertical=sla_precise_plane_cut(*object,Vec3d::UnitX(),5.);
    REQUIRE(vertical.valid);
    std::vector<double> split;
    for(const auto* part:vertical.pieces)split.push_back(std::abs(its_volume(part->mesh().its)));
    std::sort(split.begin(),split.end());REQUIRE(split.size()==2);
    CHECK(split[0]==Catch::Approx(750.).margin(.05));CHECK(split[1]==Catch::Approx(2250.).margin(.05));
    CHECK_FALSE(sla_precise_plane_cut(*object,Vec3d::Zero(),5.).valid);
    CHECK_FALSE(sla_precise_plane_cut(*object,diagonal,100.).valid);
    CHECK(object->sla_support_points==points);CHECK(object->sla_drain_holes==holes);
    CHECK_FALSE(sla_precise_horizontal_cut(*object,0.).valid);
    CHECK_FALSE(sla_precise_horizontal_cut(*object,15.).valid);
    object->add_instance();
    CHECK_FALSE(sla_precise_horizontal_cut(*object,6.).valid);
}

TEST_CASE("SLA validated solid Boolean keeps all physical result components", "[Model][SLA]")
{
    using MeshBoolean::SLABooleanOperation;
    const auto a=make_cube(10,10,10);
    auto b=make_cube(10,10,10);b.translate(5,2,1);
    const auto union_result=MeshBoolean::sla_validated_boolean(a,b,SLABooleanOperation::Union);
    REQUIRE(union_result.valid);
    CHECK_FALSE(union_result.empty);
    CHECK(union_result.result_volume==Catch::Approx(1640.).margin(.05));
    CHECK(its_num_open_edges(union_result.mesh)==0);
    const auto difference=MeshBoolean::sla_validated_boolean(a,b,SLABooleanOperation::Difference);
    REQUIRE(difference.valid);
    CHECK(difference.result_volume==Catch::Approx(640.).margin(.05));
    CHECK(its_num_open_edges(difference.mesh)==0);
    const auto intersection=MeshBoolean::sla_validated_boolean(a,b,SLABooleanOperation::Intersection);
    REQUIRE(intersection.valid);
    CHECK(intersection.result_volume==Catch::Approx(360.).margin(.05));
    CHECK(its_num_open_edges(intersection.mesh)==0);
    CHECK(std::abs(its_volume(a.its))==Catch::Approx(1000.));
    CHECK(std::abs(its_volume(b.its))==Catch::Approx(1000.));
    auto far=make_cube(10,10,10);far.translate(25,0,0);
    const auto separate=MeshBoolean::sla_validated_boolean(a,far,SLABooleanOperation::Union);
    REQUIRE(separate.valid);
    CHECK(separate.result_volume==Catch::Approx(2000.).margin(.05));
    CHECK(its_split(separate.mesh).size()==2);
    const auto no_overlap=MeshBoolean::sla_validated_boolean(a,far,SLABooleanOperation::Intersection);
    CHECK(no_overlap.valid);
    CHECK(no_overlap.empty);
    auto open=a.its;open.indices.pop_back();
    CHECK_FALSE(MeshBoolean::sla_validated_boolean(TriangleMesh(open),b,SLABooleanOperation::Union).valid);
}

TEST_CASE("GOO V3.0 inspection checks real binary runs and retains original grayscale values", "[Model][SLA]")
{
    auto fixture=[] {
        std::vector<uint8_t> bytes(195477,0);
        const std::array<uint8_t,8> magic={7,0,0,0,0x44,0x4c,0x50,0};
        auto put16=[](std::vector<uint8_t>& buf,size_t off,unsigned v){buf[off]=uint8_t(v>>8);buf[off+1]=uint8_t(v);};
        auto put32=[](std::vector<uint8_t>& buf,size_t off,uint32_t v){for(size_t i=0;i<4;++i)buf[off+i]=uint8_t(v>>(24-8*i));};
        auto putfloat=[&](std::vector<uint8_t>& buf,size_t off,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(buf,off,v);};
        std::memcpy(bytes.data(),"V3.0",4);std::copy(magic.begin(),magic.end(),bytes.begin()+4);
        std::memcpy(bytes.data()+92,"GOO test fixture",16);
        bytes[27106]=13;bytes[27107]=10;bytes[195308]=13;bytes[195309]=10;
        put32(bytes,195310,2);put16(bytes,195314,4);put16(bytes,195316,2);bytes[195318]=1;
        putfloat(bytes,195320,4.f);putfloat(bytes,195324,2.f);putfloat(bytes,195328,20.f);
        putfloat(bytes,195332,.05f);putfloat(bytes,195336,3.f);putfloat(bytes,195369,20.f);
        put32(bytes,195373,1);put16(bytes,195441,255);put16(bytes,195443,255);
        put32(bytes,195470,195477);bytes[195474]=1;
        auto layer=[&](float z,float exposure,const std::vector<uint8_t>& rle) {
            std::vector<uint8_t> def(70,0);putfloat(def,6,z);putfloat(def,10,exposure);put16(def,62,255);
            def[64]=13;def[65]=10;put32(def,66,uint32_t(rle.size()));
            bytes.insert(bytes.end(),def.begin(),def.end());bytes.insert(bytes.end(),rle.begin(),rle.end());
            bytes.push_back(13);bytes.push_back(10);
        };
        // Independent literal bytes: black 2, gray128 x2, +1, -1, white 2.
        layer(.05f,20.f,{0x55,0x02,0x42,0x80,0x81,0xa1,0xc2,0x57});
        layer(.10f,3.f,{0x55,0x08,0xf7});
        bytes.insert(bytes.end(),3,0);bytes.insert(bytes.end(),magic.begin(),magic.end());
        return bytes;
    };
    auto bytes=fixture();
    auto write=[](const std::string& filename,const std::vector<uint8_t>& data) {
        std::ofstream out(std::filesystem::u8path(filename),std::ios::binary);
        out.write(reinterpret_cast<const char*>(data.data()),std::streamsize(data.size()));
        REQUIRE(bool(out));
    };
    ScopedTemporaryFile good(".goo");write(good.string(),bytes);
    const auto report=inspect_goo_file(good.string());
    CHECK(report.version=="V3.0");
    REQUIRE(report.layers.size()==2);
    CHECK(report.declared_layers==2);
    CHECK(report.width==4);
    CHECK(report.height==2);
    CHECK(report.mirror_x);
    CHECK_FALSE(report.mirror_y);
    CHECK(report.black==10);
    CHECK(report.gray==4);
    CHECK(report.white==2);
    CHECK(report.layers[0].z==Catch::Approx(.05));
    CHECK(report.layers[0].exposure==Catch::Approx(20.));
    CHECK(report.layers[1].exposure==Catch::Approx(3.));
    const auto first=read_goo_layer(good.string(),report,0);
    CHECK((first.pixels==std::vector<uint8_t>{0,0,128,128,129,128,255,255}));
    const auto second=read_goo_layer(good.string(),report,1);
    CHECK((second.pixels==std::vector<uint8_t>(8,0)));
    const auto canceled=inspect_goo_file(good.string(),[](size_t n,size_t){return n<1;});
    CHECK(canceled.canceled);
    CHECK_THROWS(read_goo_layer(good.string(),canceled,0));
    CHECK_THROWS(read_goo_layer(good.string(),report,2));
    {
        ScopedTemporaryFile png_file(".png"),archive_file(".zip"),cancel_file(".zip");
        REQUIRE_NOTHROW(save_goo_layer_png(good.string(),report,0,png_file.string()));
        std::ifstream input(std::filesystem::u8path(png_file.string()),std::ios::binary);
        const std::vector<uint8_t> png_bytes((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
        png::ImageGreyscale decoded{};
        REQUIRE(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},decoded));
        CHECK(decoded.cols==4);CHECK(decoded.rows==2);
        CHECK((decoded.buf==std::vector<uint8_t>{0,0,128,128,129,128,255,255}));
        CHECK_THROWS(save_goo_layer_png(good.string(),report,0,png_file.string()));
        REQUIRE(export_goo_exposure_zip(good.string(),report,archive_file.string()));
        struct ArchiveReader{mz_zip_archive zip{};~ArchiveReader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
        REQUIRE(open_zip_reader(&reader.zip,archive_file.string()));
        CHECK(mz_zip_reader_get_num_files(&reader.zip)==4);
        size_t csv_size=0;auto* csv_data=mz_zip_reader_extract_file_to_heap(&reader.zip,"layers.csv",&csv_size,0);
        REQUIRE(csv_data);const std::string csv(static_cast<const char*>(csv_data),csv_size);mz_free(csv_data);
        CHECK(csv.find("physical_layer,original_plane")==0);
        CHECK(csv.find("layers/000002-plane-01.png")!=std::string::npos);
        for(size_t l=0;l<2;++l){
            char name[64];std::snprintf(name,sizeof(name),"layers/%06u-plane-01.png",unsigned(l+1));
            size_t size=0;auto* data=mz_zip_reader_extract_file_to_heap(&reader.zip,name,&size,0);
            REQUIRE(data);png::ImageGreyscale image{};
            const bool ok=png::decode_png(png::ReadBuf{static_cast<const uint8_t*>(data),size},image);mz_free(data);
            REQUIRE(ok);CHECK(image.buf==read_goo_layer(good.string(),report,l).pixels);
        }
        CHECK_FALSE(export_goo_exposure_zip(good.string(),report,cancel_file.string(),[](int n){return n<50;}));
        CHECK_FALSE(boost::filesystem::exists(cancel_file.path()));
        CHECK_THROWS(export_goo_exposure_zip(good.string(),report,archive_file.string()));
    }
    // Same length, timestamp, manufacturer checksum and gray counts, but a
    // different order of actual differential grayscale values.
    {
        auto changed=bytes;std::swap(changed[195477+70+4],changed[195477+70+5]);
        const auto stamp=std::filesystem::last_write_time(std::filesystem::u8path(good.string()));
        write(good.string(),changed);std::filesystem::last_write_time(std::filesystem::u8path(good.string()),stamp);
        const auto different=inspect_goo_file(good.string());
        CHECK(different.layers[0].checksum==report.layers[0].checksum);
        CHECK(different.layers[0].gray==report.layers[0].gray);
        CHECK(different.layers[0].fingerprint!=report.layers[0].fingerprint);
        CHECK_THROWS(read_goo_layer(good.string(),report,0));
        ScopedTemporaryFile rejected(".png");CHECK_THROWS(save_goo_layer_png(good.string(),report,0,rejected.string()));
        CHECK_FALSE(boost::filesystem::exists(rejected.path()));
        write(good.string(),bytes);std::filesystem::last_write_time(std::filesystem::u8path(good.string()),stamp);
    }


    auto corrupt=bytes;corrupt[195477+70+2]^=1;
    ScopedTemporaryFile bad(".goo");write(bad.string(),corrupt);
    CHECK_THROWS(inspect_goo_file(bad.string())); // checksum
    corrupt=bytes;corrupt[195477+70+1]=0x03;corrupt[195477+70+7]=0x56;
    write(bad.string(),corrupt);CHECK_THROWS(inspect_goo_file(bad.string())); // checksum valid, pixel overrun
    corrupt=bytes;corrupt[195477+70+1]=0x01;corrupt[195477+70+7]=0x58;
    write(bad.string(),corrupt);CHECK_THROWS(inspect_goo_file(bad.string())); // incomplete image
    corrupt=bytes;corrupt.back()^=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_goo_file(bad.string()));
    corrupt=bytes;corrupt.pop_back();write(bad.string(),corrupt);CHECK_THROWS(inspect_goo_file(bad.string()));
    corrupt=bytes;corrupt[195474]=0;write(bad.string(),corrupt);CHECK_THROWS(inspect_goo_file(bad.string()));
    // Long runs use the low nibble plus big-endian length bytes.
    auto long_run=bytes;
    long_run.resize(195477+70);
    auto put16=[](std::vector<uint8_t>& b,size_t off,unsigned v){b[off]=uint8_t(v>>8);b[off+1]=uint8_t(v);};
    auto put32=[](std::vector<uint8_t>& b,size_t off,uint32_t v){for(size_t i=0;i<4;++i)b[off+i]=uint8_t(v>>(24-8*i));};
    put32(long_run,195310,1);put16(long_run,195314,2048);put16(long_run,195316,513);
    // 1,050,624 pixels = 0x100800. Three high-byte length, low nibble zero.
    const std::vector<uint8_t> payload={0x55,0x30,0x01,0x00,0x80,0x4e};
    put32(long_run,195477+66,uint32_t(payload.size()));
    long_run.insert(long_run.end(),payload.begin(),payload.end());
    long_run.push_back(13);long_run.push_back(10);
    long_run.insert(long_run.end(),bytes.end()-11,bytes.end());
    ScopedTemporaryFile large(".goo");write(large.string(),long_run);
    const auto big=inspect_goo_file(large.string());
    CHECK(big.black==1050624);
    CHECK(big.gray==0);
    CHECK(big.white==0);
    REQUIRE(big.layers.size()==1);
    const auto original=read_goo_layer(large.string(),big,0);
    CHECK(original.pixels.size()==1050624);
    CHECK(std::all_of(original.pixels.begin(),original.pixels.end(),[](uint8_t v){return v==0;}));
    // Create an independent native SL1 exposure archive with a physically
    // matching layout and genuinely different grayscale pixels.
    ScopedTemporaryFile sl1(".sl1");
    const std::array<std::array<uint8_t,8>,2> masks={{{255,255,32,32,32,0,0,0},{9,10,200,201,255,0,128,127}}};
    {
        Zipper zip(sl1.string(),Zipper::NO_COMPRESSION);
        zip.add_entry("config.ini");zip<<"jobDir = goo_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
        zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
        for(size_t i=0;i<masks.size();++i) {
            const auto png=sla::PNGRasterEncoder{}(masks[i].data(),4,2,1);
            REQUIRE(png.size()>0);
            zip.add_entry("goo_source0000"+std::to_string(i)+".png",png.data(),png.size());
        }
        zip.finalize();
    }
    ScopedTemporaryFile output(".goo");
    REQUIRE(export_goo_with_template(sl1.string(),good.string(),output.string()));
    const auto exported=inspect_goo_file(output.string());
    CHECK(exported.machine==report.machine);
    CHECK(exported.width==4);
    CHECK(exported.height==2);
    CHECK(exported.mirror_x);
    for(size_t i=0;i<masks.size();++i) {
        const auto img=read_goo_layer(output.string(),exported,i);
        CHECK(std::equal(masks[i].begin(),masks[i].end(),img.pixels.begin(),img.pixels.end()));
        CHECK(exported.layers[i].z==report.layers[i].z);
        CHECK(exported.layers[i].exposure==report.layers[i].exposure);
    }
    CHECK_THROWS(export_goo_with_template(sl1.string(),good.string(),output.string()));
    {
        std::ifstream in(std::filesystem::u8path(good.string()),std::ios::binary);
        const std::vector<uint8_t> unchanged((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
        CHECK(unchanged==bytes);
    }
    ScopedTemporaryFile canceled_output(".goo");
    CHECK_FALSE(export_goo_with_template(sl1.string(),good.string(),canceled_output.string(),[](int percent){return percent<50;}));
    CHECK_FALSE(boost::filesystem::exists(canceled_output.path()));
    corrupt=bytes;corrupt[195318]=0;write(bad.string(),corrupt);
    ScopedTemporaryFile mismatch(".goo");
    CHECK_THROWS(export_goo_with_template(sl1.string(),bad.string(),mismatch.string()));
    CHECK_FALSE(boost::filesystem::exists(mismatch.path()));


}

TEST_CASE("Unencrypted PHZ v2 native exposure inspection verifies literal colors and repeat runs", "[Model][SLA]")
{
    auto phz_fixture=[] {
        std::vector<uint8_t> bytes(341,0);
        auto put16=[](std::vector<uint8_t>& b,size_t o,unsigned v){b[o]=uint8_t(v);b[o+1]=uint8_t(v>>8);};
        auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
        auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
        put32(bytes,0,0x9fda83ae);put32(bytes,4,2);putfloat(bytes,8,.05f);putfloat(bytes,12,3.f);putfloat(bytes,16,20.f);
        put32(bytes,20,1);put32(bytes,24,4);put32(bytes,28,2);put32(bytes,36,216);put32(bytes,40,2);put32(bytes,44,296);
        put32(bytes,52,1);put32(bytes,56,1);put16(bytes,60,255);put16(bytes,62,255);putfloat(bytes,72,.1f);
        putfloat(bytes,76,4.f);putfloat(bytes,80,2.f);putfloat(bytes,84,20.f);
        putfloat(bytes,92,1.f);putfloat(bytes,96,1.f);put32(bytes,100,1);
        put32(bytes,144,288);put32(bytes,148,8);put32(bytes,176,28);
        auto layer=[&](size_t off,float z,float exposure,uint32_t address,uint32_t size){
            putfloat(bytes,off,z);putfloat(bytes,off+4,exposure);putfloat(bytes,off+8,1.f);
            put32(bytes,off+12,address);put32(bytes,off+16,size);
        };
        layer(216,.05f,20.f,332,7);layer(252,.1f,3.f,339,2);
        const std::string machine="PHZ test";std::copy(machine.begin(),machine.end(),bytes.begin()+288);
        put32(bytes,296,2);put32(bytes,300,2);put32(bytes,304,328);put32(bytes,308,4);
        put16(bytes,328,0xffff);put16(bytes,330,0x3003);
        // PHZ literal color then low-bit repeat count; unlike CTB RLE7.
        const std::array<uint8_t,9> rle={0x80,1,0x82,0x83,0xfe,2,0xfc,0x80,7};
        std::copy(rle.begin(),rle.end(),bytes.begin()+332);
        return bytes;
    };
    const auto bytes=phz_fixture();
    auto write=[](const std::string& path,const std::vector<uint8_t>& data){
        std::ofstream out(std::filesystem::u8path(path),std::ios::binary);
        out.write(reinterpret_cast<const char*>(data.data()),std::streamsize(data.size()));REQUIRE(bool(out));
    };
    ScopedTemporaryFile good(".phz"),bad(".phz");write(good.string(),bytes);
    const auto report=inspect_phz_v2(good.string());
    REQUIRE(report.layers.size()==2);CHECK(report.width==4);CHECK(report.height==2);
    CHECK(report.machine=="PHZ test");CHECK(report.previews==1);CHECK(report.mirrored);
    CHECK(report.black==10);CHECK(report.gray==3);CHECK(report.white==3);
    CHECK((read_phz_v2_layer(good.string(),report,0).pixels==std::vector<uint8_t>{0,0,4,7,255,255,255,248}));
    CHECK((read_phz_v2_layer(good.string(),report,1).pixels==std::vector<uint8_t>(8,0)));
    const auto canceled=inspect_phz_v2(good.string(),[](size_t i,size_t){return i<1;});
    CHECK(canceled.canceled);CHECK_THROWS(read_phz_v2_layer(good.string(),canceled,0));
    CHECK_THROWS(read_phz_v2_layer(good.string(),report,2));
    {
        ScopedTemporaryFile png_file(".png"),archive_file(".zip"),cancel_file(".zip");
        REQUIRE_NOTHROW(save_phz_v2_layer_png(good.string(),report,0,png_file.string()));
        std::ifstream input(std::filesystem::u8path(png_file.string()),std::ios::binary);
        const std::vector<uint8_t> png_bytes((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
        png::ImageGreyscale decoded{};
        REQUIRE(png::decode_png(png::ReadBuf{png_bytes.data(),png_bytes.size()},decoded));
        CHECK(decoded.cols==4);CHECK(decoded.rows==2);
        CHECK((decoded.buf==std::vector<uint8_t>{0,0,4,7,255,255,255,248}));
        CHECK_THROWS(save_phz_v2_layer_png(good.string(),report,0,png_file.string()));
        REQUIRE(export_phz_v2_exposure_zip(good.string(),report,archive_file.string()));
        struct ArchiveReader{mz_zip_archive zip{};~ArchiveReader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
        REQUIRE(open_zip_reader(&reader.zip,archive_file.string()));
        CHECK(mz_zip_reader_get_num_files(&reader.zip)==4);
        size_t csv_size=0;auto* csv_data=mz_zip_reader_extract_file_to_heap(&reader.zip,"layers.csv",&csv_size,0);
        REQUIRE(csv_data);const std::string csv(static_cast<const char*>(csv_data),csv_size);mz_free(csv_data);
        CHECK(csv.find("physical_layer,original_plane")==0);
        CHECK(csv.find("layers/000002-plane-01.png")!=std::string::npos);
        for(size_t l=0;l<2;++l){
            char name[64];std::snprintf(name,sizeof(name),"layers/%06u-plane-01.png",unsigned(l+1));
            size_t size=0;auto* data=mz_zip_reader_extract_file_to_heap(&reader.zip,name,&size,0);
            REQUIRE(data);png::ImageGreyscale image{};
            const bool ok=png::decode_png(png::ReadBuf{static_cast<const uint8_t*>(data),size},image);mz_free(data);
            REQUIRE(ok);CHECK(image.buf==read_phz_v2_layer(good.string(),report,l).pixels);
        }
        CHECK_FALSE(export_phz_v2_exposure_zip(good.string(),report,cancel_file.string(),[](int n){return n<50;}));
        CHECK_FALSE(boost::filesystem::exists(cancel_file.path()));
        CHECK_THROWS(export_phz_v2_exposure_zip(good.string(),report,archive_file.string()));
    }

    auto corrupt=bytes;corrupt[88]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[4]=3;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[236]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[332]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[333]=0;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[333]=2;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[337]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[228]=216;corrupt[229]=0;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt[330]=4;write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    corrupt=bytes;corrupt.pop_back();write(bad.string(),corrupt);CHECK_THROWS(inspect_phz_v2(bad.string()));
    auto large=bytes;large.resize(252);
    auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
    put32(large,24,260);put32(large,28,1);put32(large,40,1);put32(large,44,0);
    put32(large,144,0);put32(large,148,0);put32(large,228,252);put32(large,232,4);
    const std::array<uint8_t,4> repeated={0xfe,127,127,5};large.insert(large.end(),repeated.begin(),repeated.end());
    ScopedTemporaryFile long_run(".phz");write(long_run.string(),large);
    const auto lr=inspect_phz_v2(long_run.string());CHECK(lr.white==260);
    CHECK((read_phz_v2_layer(long_run.string(),lr,0).pixels==std::vector<uint8_t>(260,255)));
    auto complete=bytes;
    auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
    putfloat(complete,108,5.f);putfloat(complete,112,60.f);putfloat(complete,116,4.f);
    putfloat(complete,120,80.f);putfloat(complete,124,100.f);putfloat(complete,128,10.f);
    putfloat(complete,132,11.f);putfloat(complete,136,12.f);
    ScopedTemporaryFile templ(".phz");write(templ.string(),complete);
    const auto tp=inspect_phz_v2(templ.string());CHECK(tp.machine=="PHZ test");
    const std::array<std::array<uint8_t,8>,2> masks={{{255,255,32,32,32,0,0,0},{4,7,200,203,255,0,128,127}}};
    auto write_source=[&](const std::string& file,bool lossy,bool mirror=true){
        Zipper zip(file,Zipper::NO_COMPRESSION);
        zip.add_entry("config.ini");zip<<"jobDir = phz_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
        zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = "<<(mirror?1:0)<<"\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
        for(size_t i=0;i<masks.size();++i){
            auto pixels=masks[i];if(lossy&&i==0)pixels[2]=33;
            const auto png=sla::PNGRasterEncoder{}(pixels.data(),4,2,1);REQUIRE(png.size()>0);
            zip.add_entry("phz_source0000"+std::to_string(i)+".png",png.data(),png.size());
        }zip.finalize();
    };
    ScopedTemporaryFile sl1(".sl1"),output(".phz");write_source(sl1.string(),false);
    REQUIRE(export_phz_v2_with_template(sl1.string(),templ.string(),output.string()));
    const auto converted=inspect_phz_v2(output.string());REQUIRE(converted.layers.size()==2);
    CHECK(converted.machine==tp.machine);CHECK(converted.previews==1);
    for(size_t i=0;i<masks.size();++i){
        const auto image=read_phz_v2_layer(output.string(),converted,i);
        CHECK(std::equal(image.pixels.begin(),image.pixels.end(),masks[i].begin(),masks[i].end()));
        CHECK(converted.layers[i].z==tp.layers[i].z);CHECK(converted.layers[i].exposure==tp.layers[i].exposure);
        CHECK(converted.layers[i].light_off==tp.layers[i].light_off);
    }
    std::ifstream raw(std::filesystem::u8path(output.string()),std::ios::binary);
    const std::vector<uint8_t> result_bytes((std::istreambuf_iterator<char>(raw)),std::istreambuf_iterator<char>());
    REQUIRE(result_bytes.size()>=216);
    CHECK(std::all_of(result_bytes.begin()+128,result_bytes.begin()+140,[](uint8_t x){return x==0;}));
    CHECK(std::equal(complete.begin()+108,complete.begin()+128,result_bytes.begin()+108));
    auto read32=[&](size_t p){REQUIRE(p+4<=result_bytes.size());return uint32_t(result_bytes[p])|(uint32_t(result_bytes[p+1])<<8)|(uint32_t(result_bytes[p+2])<<16)|(uint32_t(result_bytes[p+3])<<24);};
    const uint32_t thumbnail=read32(44),thumbnail_data=read32(thumbnail+8),thumbnail_size=read32(thumbnail+12);
    REQUIRE(uint64_t(thumbnail_data)+thumbnail_size<=result_bytes.size());
    CHECK((std::vector<uint8_t>(result_bytes.begin()+thumbnail_data,result_bytes.begin()+thumbnail_data+thumbnail_size)==
        std::vector<uint8_t>{0,0,0xcf,0x7b,0x20,0,1,0x30}));
    std::ifstream original_template(std::filesystem::u8path(templ.string()),std::ios::binary);
    CHECK((std::vector<uint8_t>((std::istreambuf_iterator<char>(original_template)),std::istreambuf_iterator<char>())==complete));
    CHECK_THROWS(export_phz_v2_with_template(sl1.string(),templ.string(),output.string()));
    ScopedTemporaryFile cancel_output(".phz");
    CHECK_FALSE(export_phz_v2_with_template(sl1.string(),templ.string(),cancel_output.string(),[](int n){return n<65;}));
    CHECK_FALSE(boost::filesystem::exists(cancel_output.path()));
    ScopedTemporaryFile lossy(".sl1"),refused(".phz");write_source(lossy.string(),true);
    CHECK_THROWS(export_phz_v2_with_template(lossy.string(),templ.string(),refused.string()));
    CHECK_FALSE(boost::filesystem::exists(refused.path()));
    ScopedTemporaryFile mismatch(".sl1");write_source(mismatch.string(),false,false);
    CHECK_THROWS(export_phz_v2_with_template(mismatch.string(),templ.string(),refused.string()));
    CHECK_FALSE(boost::filesystem::exists(refused.path()));
    CHECK((encode_phz_v2_exposure(std::vector<uint8_t>{255,255,255,255},4,1)==std::vector<uint8_t>{0xff,1,0xff,1}));
    CHECK_THROWS(encode_phz_v2_exposure(std::vector<uint8_t>{33,2},2,1));

}
TEST_CASE("Unencrypted CTB v2 verifies offsets and exact seven-bit exposure runs", "[Model][SLA]")
{
    auto fixture=[] {
        std::vector<uint8_t> bytes(230,0);
        auto put16=[](std::vector<uint8_t>& b,size_t o,unsigned v){b[o]=uint8_t(v);b[o+1]=uint8_t(v>>8);};
        auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
        auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
        put32(bytes,0,0x12fd0086);put32(bytes,4,2);
        putfloat(bytes,8,4.f);putfloat(bytes,12,2.f);putfloat(bytes,16,20.f);
        putfloat(bytes,28,.1f);putfloat(bytes,32,.05f);putfloat(bytes,36,3.f);putfloat(bytes,40,20.f);putfloat(bytes,44,1.f);
        put32(bytes,48,1);put32(bytes,52,4);put32(bytes,56,2);put32(bytes,64,112);put32(bytes,68,2);put32(bytes,72,184);
        put32(bytes,80,1);put32(bytes,92,1);put16(bytes,96,255);put16(bytes,98,255);
        auto layer=[&](size_t off,float z,float exp,uint32_t addr,uint32_t len){
            putfloat(bytes,off,z);putfloat(bytes,off+4,exp);putfloat(bytes,off+8,1.f);
            put32(bytes,off+12,addr);put32(bytes,off+16,len);put32(bytes,off+24,36);
        };
        layer(112,.05f,20.f,220,8);layer(148,.1f,3.f,228,2);
        // Small actual RGB565 RLE15 preview: four white pixels.
        put32(bytes,184,2);put32(bytes,188,2);put32(bytes,192,216);put32(bytes,196,4);
        put16(bytes,216,0xffff);put16(bytes,218,0x3003);
        // CTB RLE7: code2 x2, white, black, code64 x2, code1, white.
        const std::array<uint8_t,10> rle={0x82,2,0x7f,0,0xc0,2,1,0x7f,0x80,8};
        std::copy(rle.begin(),rle.end(),bytes.begin()+220);
        return bytes;
    };
    const auto original=fixture();
    auto write=[](const std::string& filename,const std::vector<uint8_t>& data) {
        std::ofstream out(std::filesystem::u8path(filename),std::ios::binary);
        out.write(reinterpret_cast<const char*>(data.data()),std::streamsize(data.size()));
        REQUIRE(bool(out));
    };
    ScopedTemporaryFile good(".ctb");write(good.string(),original);
    const auto report=inspect_ctb_v2(good.string());
    REQUIRE(report.layers.size()==2);
    CHECK(report.width==4);CHECK(report.height==2);
    CHECK(report.mirrored);CHECK(report.previews==1);
    CHECK(report.black==9);CHECK(report.gray==5);CHECK(report.white==2);
    CHECK(report.layers[0].z==Catch::Approx(.05));
    CHECK(report.layers[0].exposure==Catch::Approx(20.));
    CHECK((read_ctb_v2_layer(good.string(),report,0).pixels==std::vector<uint8_t>{5,5,255,0,129,129,3,255}));
    CHECK((read_ctb_v2_layer(good.string(),report,1).pixels==std::vector<uint8_t>(8,0)));
    auto canceled=inspect_ctb_v2(good.string(),[](size_t i,size_t){return i<1;});
    CHECK(canceled.canceled);CHECK_THROWS(read_ctb_v2_layer(good.string(),canceled,0));
    CHECK_THROWS(read_ctb_v2_layer(good.string(),report,2));
    // Explicit independent bilevel fixture matching Catibo's documented
    // CBDDLP v2 RLE1, not an actual printer profile.
    auto cbd=original;cbd[0]=0x19;cbd[1]=0x00;cbd[128]=4;
    cbd[220]=0x82;cbd[221]=0x02;cbd[222]=0x81;cbd[223]=0x03;
    cbd[228]=0x04;cbd[229]=0x84;
    ScopedTemporaryFile cbd_file(".cbddlp");write(cbd_file.string(),cbd);
    const auto bilevel=inspect_ctb_family_v2(cbd_file.string());
    REQUIRE(bilevel.cbddlp);REQUIRE(bilevel.layers.size()==2);
    CHECK(bilevel.black==9);CHECK(bilevel.white==7);CHECK(bilevel.gray==0);
    CHECK((read_ctb_family_v2_layer(cbd_file.string(),bilevel,0).pixels==std::vector<uint8_t>{255,255,0,0,255,0,0,0}));
    CHECK((read_ctb_family_v2_layer(cbd_file.string(),bilevel,1).pixels==std::vector<uint8_t>{0,0,0,0,255,255,255,255}));
    CHECK_THROWS(inspect_ctb_v2(cbd_file.string()));CHECK_THROWS(read_ctb_v2_layer(cbd_file.string(),bilevel,0));
    CHECK_FALSE(inspect_ctb_family_v2(good.string()).cbddlp);
    auto many=original;many.resize(256,0);
    auto multi_u32=[](std::vector<uint8_t>& data,size_t off,uint32_t v){for(size_t i=0;i<4;++i)data[off+i]=uint8_t(v>>(8*i));};
    auto multi_float=[&](size_t off,float f){uint32_t v=0;std::memcpy(&v,&f,4);multi_u32(many,off,v);};
    multi_u32(many,0,0x12fd0019);multi_u32(many,72,0);multi_u32(many,92,2);
    std::fill(many.begin()+112,many.end(),0);
    const std::array<std::array<uint8_t,2>,4> runs={{{0x82,6},{4,0x84},{0x84,4},{2,0x86}}};
    for(size_t i=0;i<runs.size();++i){
        const size_t at=112+i*36;multi_float(at,float(i%2+1)*.05f);multi_float(at+4,1.f);multi_float(at+8,1.f);
        multi_u32(many,at+12,uint32_t(many.size()));multi_u32(many,at+16,2);multi_u32(many,at+24,36);
        many.insert(many.end(),runs[i].begin(),runs[i].end());
    }
    ScopedTemporaryFile multi(".cbddlp");write(multi.string(),many);
    const auto planes=inspect_ctb_family_v2(multi.string());REQUIRE(planes.cbddlp);CHECK(planes.layer_count==2);CHECK(planes.plane_count==2);
    REQUIRE(planes.layers.size()==4);CHECK(planes.white==16);CHECK(planes.black==16);CHECK(planes.gray==0);
    CHECK((read_ctb_family_v2_layer(multi.string(),planes,0,0).pixels==std::vector<uint8_t>{255,255,0,0,0,0,0,0}));
    CHECK((read_ctb_family_v2_layer(multi.string(),planes,0,1).pixels==std::vector<uint8_t>{255,255,255,255,0,0,0,0}));
    CHECK((read_ctb_family_v2_layer(multi.string(),planes,1,1).pixels==std::vector<uint8_t>{0,0,255,255,255,255,255,255}));
    CHECK_THROWS(read_ctb_family_v2_layer(multi.string(),planes,2,0));CHECK_THROWS(read_ctb_family_v2_layer(multi.string(),planes,0,2));
    auto broken=many;multi_u32(broken,92,5);write(multi.string(),broken);CHECK_THROWS(inspect_ctb_family_v2(multi.string()));
    broken=many;broken[184]=0;broken[185]=0;broken[186]=0;broken[187]=0;write(multi.string(),broken);CHECK_THROWS(inspect_ctb_family_v2(multi.string()));
    write(multi.string(),many);
    const auto export_planes=inspect_ctb_family_v2(multi.string());
    ScopedTemporaryFile png_file(".png"),plane_zip(".zip"),cancel_zip(".zip");
    REQUIRE_NOTHROW(save_ctb_family_layer_png(multi.string(),export_planes,1,1,png_file.string()));
    std::ifstream image_file(std::filesystem::u8path(png_file.string()),std::ios::binary);
    const std::vector<uint8_t> image_bytes((std::istreambuf_iterator<char>(image_file)),std::istreambuf_iterator<char>());
    png::ImageGreyscale original_image{};
    REQUIRE(png::decode_png(png::ReadBuf{image_bytes.data(),image_bytes.size()},original_image));
    CHECK((original_image.buf==std::vector<uint8_t>{0,0,255,255,255,255,255,255}));
    CHECK_THROWS(save_ctb_family_layer_png(multi.string(),export_planes,1,1,png_file.string()));
    REQUIRE(export_ctb_family_exposure_zip(multi.string(),export_planes,plane_zip.string()));
    struct PlaneReader{mz_zip_archive zip{};~PlaneReader(){if(zip.m_pState)close_zip_reader(&zip);}} plane_reader;
    REQUIRE(open_zip_reader(&plane_reader.zip,plane_zip.string()));
    CHECK(mz_zip_reader_get_num_files(&plane_reader.zip)==6);
    size_t csv_size=0;auto* csv_data=mz_zip_reader_extract_file_to_heap(&plane_reader.zip,"layers.csv",&csv_size,0);
    REQUIRE(csv_data);const std::string csv(static_cast<const char*>(csv_data),csv_size);mz_free(csv_data);
    CHECK(csv.find("physical_layer,original_plane") == 0);CHECK(csv.find("layers/000002-plane-02.png")!=std::string::npos);
    for(size_t plane=0;plane<2;++plane)for(size_t l=0;l<2;++l){
        char name[64];std::snprintf(name,sizeof(name),"layers/%06u-plane-%02u.png",unsigned(l+1),unsigned(plane+1));
        size_t size=0;auto* data=mz_zip_reader_extract_file_to_heap(&plane_reader.zip,name,&size,0);
        REQUIRE(data);png::ImageGreyscale image{};
        const bool ok=png::decode_png(png::ReadBuf{static_cast<const uint8_t*>(data),size},image);mz_free(data);
        REQUIRE(ok);CHECK(image.buf==read_ctb_family_v2_layer(multi.string(),export_planes,l,plane).pixels);
    }
    CHECK_FALSE(export_ctb_family_exposure_zip(multi.string(),export_planes,cancel_zip.string(),[](int n){return n<50;}));
    CHECK_FALSE(boost::filesystem::exists(cancel_zip.path()));
    CHECK_THROWS(export_ctb_family_exposure_zip(multi.string(),export_planes,plane_zip.string()));
    auto cbd_bad=cbd;cbd_bad[92]=2;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    cbd_bad=cbd;cbd_bad[220]=0x80;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    cbd_bad=cbd;cbd_bad[220]=0x89;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    cbd_bad=cbd;cbd_bad[223]=0x02;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    cbd_bad=cbd;cbd_bad[4]=1;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    cbd_bad=cbd;cbd_bad[100]=1;write(cbd_file.string(),cbd_bad);CHECK_THROWS(inspect_ctb_family_v2(cbd_file.string()));
    ScopedTemporaryFile bad(".ctb");
    auto corrupt=original;corrupt[100]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // encryption
    corrupt=original;corrupt[4]=3;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // other version
    corrupt=original;corrupt[92]=2;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // AA records
    corrupt=original;corrupt[124]=112;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // layer overlaps table
    corrupt=original;corrupt[221]=3;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // overrun
    corrupt=original;corrupt[221]=1;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // incomplete
    corrupt=original;corrupt[221]=0xf0;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // invalid run prefix
    corrupt=original;corrupt[218]=0x04;write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // thumbnail overrun
    corrupt=original;corrupt.pop_back();write(bad.string(),corrupt);CHECK_THROWS(inspect_ctb_v2(bad.string())); // truncation
    // Real 4-byte (28-bit) run length: a 2048 x 513 all-black exposure.
    auto large=original;large.resize(148);
    auto put32=[](std::vector<uint8_t>& b,size_t o,uint32_t v){for(size_t i=0;i<4;++i)b[o+i]=uint8_t(v>>(8*i));};
    put32(large,52,2048);put32(large,56,513);put32(large,68,1);put32(large,72,0);
    put32(large,124,148);put32(large,128,5);
    const std::array<uint8_t,5> rle={0x80,0xe0,0x10,0x08,0x00};large.insert(large.end(),rle.begin(),rle.end());
    ScopedTemporaryFile big(".ctb");write(big.string(),large);
    const auto checked=inspect_ctb_v2(big.string());
    CHECK(checked.black==1050624);
    CHECK(checked.gray==0);CHECK(checked.white==0);
    const auto img=read_ctb_v2_layer(big.string(),checked,0);
    CHECK(img.pixels.size()==1050624);

    // A complete, documented, unencrypted v2 template including actual
    // machine name and print settings. Synthetic test, not a printer profile.
    auto complete=original;complete.resize(366);
    auto putfloat=[&](std::vector<uint8_t>& b,size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(b,o,v);};
    put32(complete,84,230);put32(complete,88,60);
    put32(complete,104,290);put32(complete,108,76);
    putfloat(complete,230,5.f);putfloat(complete,234,60.f);
    putfloat(complete,238,4.f);putfloat(complete,242,80.f);putfloat(complete,246,100.f);
    putfloat(complete,250,10.f);putfloat(complete,254,11.f);putfloat(complete,258,12.f);
    putfloat(complete,262,1.f);putfloat(complete,266,1.f);put32(complete,270,1);
    const std::string machine="CTB test fixture";
    put32(complete,318,366);put32(complete,322,uint32_t(machine.size()));complete[326]=15;
    complete.insert(complete.end(),machine.begin(),machine.end());

    ScopedTemporaryFile templ(".ctb");write(templ.string(),complete);
    const auto tp=inspect_ctb_v2(templ.string());CHECK(tp.machine==machine);
    auto corrupt_name=complete;put32(corrupt_name,318,112);
    write(bad.string(),corrupt_name);CHECK_THROWS(inspect_ctb_v2(bad.string()));
    const std::array<std::array<uint8_t,8>,2> masks={{{255,255,33,33,33,0,0,0},{9,11,201,201,255,0,129,127}}};
    ScopedTemporaryFile sl1(".sl1"),out(".ctb");
    const std::array<std::array<uint8_t,8>,2> cbd_masks={{{255,0,255,0,0,255,255,0},{0,255,0,255,255,0,0,255}}};
    auto write_source=[&](const std::string& file,bool lossy,bool mirror=true,bool binary=false) {
        Zipper zip(file,Zipper::NO_COMPRESSION);
        zip.add_entry("config.ini");zip<<"jobDir = ctb_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
        zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = "<<(mirror?1:0)<<"\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
        for(size_t i=0;i<masks.size();++i) {
            auto pixels=binary?cbd_masks[i]:masks[i];if(lossy && i==0)pixels[2]=32;
            const auto png=sla::PNGRasterEncoder{}(pixels.data(),4,2,1);REQUIRE(png.size()>0);
            zip.add_entry("ctb_source0000"+std::to_string(i)+".png",png.data(),png.size());
        }
        zip.finalize();
    };
    write_source(sl1.string(),false);
    REQUIRE(export_ctb_v2_with_template(sl1.string(),templ.string(),out.string()));
    const auto converted=inspect_ctb_v2(out.string());REQUIRE(converted.layers.size()==2);
    CHECK(converted.machine==machine);CHECK(converted.mirrored);CHECK(converted.previews==1);
    // Independent fixed-byte check of the new 2x2 projection thumbnail,
    // not the unrelated template's white preview.
    std::ifstream raw_output(std::filesystem::u8path(out.string()),std::ios::binary);
    const std::vector<uint8_t> raw((std::istreambuf_iterator<char>(raw_output)),std::istreambuf_iterator<char>());
    auto read32=[&](size_t p){REQUIRE(p+4<=raw.size());return uint32_t(raw[p])|(uint32_t(raw[p+1])<<8)|(uint32_t(raw[p+2])<<16)|(uint32_t(raw[p+3])<<24);};
    const uint32_t thumbnail=read32(72),thumbnail_data=read32(thumbnail+8),thumbnail_size=read32(thumbnail+12);
    REQUIRE(uint64_t(thumbnail_data)+thumbnail_size<=raw.size());
    CHECK((std::vector<uint8_t>(raw.begin()+thumbnail_data,raw.begin()+thumbnail_data+thumbnail_size)==
        std::vector<uint8_t>{0,0,0xcf,0x7b,0x20,0,1,0x30}));
    const uint32_t actual_ext1=read32(84);REQUIRE(uint64_t(actual_ext1)+60<=raw.size());
    CHECK(std::all_of(raw.begin()+actual_ext1+20,raw.begin()+actual_ext1+32,[](uint8_t x){return x==0;}));
    for(size_t i=0;i<masks.size();++i) {
        const auto pixels=read_ctb_v2_layer(out.string(),converted,i);
        CHECK(std::equal(pixels.pixels.begin(),pixels.pixels.end(),masks[i].begin(),masks[i].end()));
        CHECK(converted.layers[i].z==tp.layers[i].z);
        CHECK(converted.layers[i].exposure==tp.layers[i].exposure);
        CHECK(converted.layers[i].light_off==tp.layers[i].light_off);
    }
    std::ifstream src(std::filesystem::u8path(templ.string()),std::ios::binary);
    const std::vector<uint8_t> unchanged((std::istreambuf_iterator<char>(src)),std::istreambuf_iterator<char>());
    CHECK(unchanged==complete);
    CHECK_THROWS(export_ctb_v2_with_template(sl1.string(),templ.string(),out.string()));
    ScopedTemporaryFile canceled_export(".ctb");
    CHECK_FALSE(export_ctb_v2_with_template(sl1.string(),templ.string(),canceled_export.string(),[](int n){return n<65;}));
    CHECK_FALSE(boost::filesystem::exists(canceled_export.path()));
    ScopedTemporaryFile lossy(".sl1"),refused(".ctb");write_source(lossy.string(),true);
    CHECK_THROWS(export_ctb_v2_with_template(lossy.string(),templ.string(),refused.string()));
    CHECK_FALSE(boost::filesystem::exists(refused.path()));
    ScopedTemporaryFile wrong_axis(".sl1");write_source(wrong_axis.string(),false,false);
    CHECK_THROWS(export_ctb_v2_with_template(wrong_axis.string(),templ.string(),refused.string()));
    CHECK_FALSE(boost::filesystem::exists(refused.path()));
    corrupt_name=complete;corrupt_name.push_back(1);write(bad.string(),corrupt_name);
    CHECK_THROWS(export_ctb_v2_with_template(sl1.string(),bad.string(),refused.string()));
    CHECK_FALSE(boost::filesystem::exists(refused.path()));
    CHECK((encode_ctb_v2_exposure(std::vector<uint8_t>{0,3,5,255})==std::vector<uint8_t>{0,1,2,127}));
    CHECK((encode_ctb_v2_exposure(std::vector<uint8_t>(128,255))==std::vector<uint8_t>{0xff,0x80,0x80}));
    CHECK_THROWS(encode_ctb_v2_exposure(std::vector<uint8_t>{1,32}));
    // True CBDDLP v2 layout with fully populated, matching template metadata.
    auto cbd_template=complete;put32(cbd_template,0,0x12fd0019);put32(cbd_template,128,4);
    put32(cbd_template,326,0);put32(cbd_template,334,1);
    cbd_template[220]=0x82;cbd_template[221]=2;cbd_template[222]=0x81;cbd_template[223]=3;
    std::fill(cbd_template.begin()+224,cbd_template.begin()+228,0);
    cbd_template[228]=4;cbd_template[229]=0x84;
    write(cbd_file.string(),cbd_template);
    const auto cp=inspect_ctb_family_v2(cbd_file.string());REQUIRE(cp.cbddlp);CHECK(cp.machine==machine);
    ScopedTemporaryFile cbd_sl1(".sl1"),cbd_out(".cbddlp"),cbd_refused(".cbddlp");
    write_source(cbd_sl1.string(),false,true,true);
    REQUIRE(export_cbddlp_v2_with_template(cbd_sl1.string(),cbd_file.string(),cbd_out.string()));
    const auto cbd_output=inspect_ctb_family_v2(cbd_out.string());REQUIRE(cbd_output.cbddlp);CHECK(cbd_output.gray==0);
    CHECK(cbd_output.machine==machine);CHECK(cbd_output.previews==cp.previews);
    for(size_t i=0;i<cbd_masks.size();++i){
        const auto layer=read_ctb_family_v2_layer(cbd_out.string(),cbd_output,i);
        CHECK(std::equal(layer.pixels.begin(),layer.pixels.end(),cbd_masks[i].begin(),cbd_masks[i].end()));
        CHECK(cbd_output.layers[i].exposure==cp.layers[i].exposure);
        CHECK(cbd_output.layers[i].light_off==cp.layers[i].light_off);
    }
    CHECK_THROWS(export_cbddlp_v2_with_template(sl1.string(),cbd_file.string(),cbd_refused.string())); // colored source not silently thresholded
    CHECK_FALSE(boost::filesystem::exists(cbd_refused.path()));
    CHECK_THROWS(export_cbddlp_v2_with_template(cbd_sl1.string(),templ.string(),cbd_refused.string())); // strict format
    CHECK_THROWS(export_cbddlp_v2_with_template(cbd_sl1.string(),multi.string(),cbd_refused.string())); // raw multi-plane inspection only
    CHECK_FALSE(boost::filesystem::exists(cbd_refused.path()));
    CHECK_FALSE(export_cbddlp_v2_with_template(cbd_sl1.string(),cbd_file.string(),cbd_refused.string(),[](int n){return n<65;}));
    CHECK_FALSE(boost::filesystem::exists(cbd_refused.path()));
    CHECK_THROWS(export_cbddlp_v2_with_template(cbd_sl1.string(),cbd_file.string(),cbd_out.string()));
    std::ifstream cbd_in(std::filesystem::u8path(cbd_file.string()),std::ios::binary);
    const std::vector<uint8_t> cbd_unchanged((std::istreambuf_iterator<char>(cbd_in)),std::istreambuf_iterator<char>());
    CHECK(cbd_unchanged==cbd_template);
    // Legacy v1: exactly the documented 108-byte header, two records,
    // actual monotone layer schedule and strict original binary masks.
    std::vector<uint8_t> photon(184,0);
    put32(photon,0,0x12fd0019);put32(photon,4,1);putfloat(photon,8,4.f);putfloat(photon,12,2.f);putfloat(photon,16,20.f);
    putfloat(photon,32,.05f);putfloat(photon,36,3.f);putfloat(photon,40,20.f);putfloat(photon,44,1.f);
    put32(photon,48,1);put32(photon,52,4);put32(photon,56,2);put32(photon,64,108);put32(photon,68,2);put32(photon,80,1);
    for(size_t i=0;i<2;++i){const size_t o=108+i*36;putfloat(photon,o,float(i+1)*.05f);putfloat(photon,o+4,i?3.f:20.f);putfloat(photon,o+8,1.f);put32(photon,o+12,uint32_t(180+i*2));put32(photon,o+16,2);}
    photon[180]=0x84;photon[181]=4;photon[182]=4;photon[183]=0x84;
    ScopedTemporaryFile photon_template(".photon"),photon_output(".photon"),photon_refused(".photon");
    write(photon_template.string(),photon);
    REQUIRE(export_photon_v1_with_template(cbd_sl1.string(),photon_template.string(),photon_output.string()));
    const auto legacy_output=inspect_ctb_family(photon_output.string());REQUIRE(legacy_output.version==1);CHECK(legacy_output.machine.empty());CHECK(legacy_output.layer_count==2);
    for(size_t i=0;i<cbd_masks.size();++i){
        const auto image=read_ctb_family_layer(photon_output.string(),legacy_output,i);
        CHECK(std::equal(image.pixels.begin(),image.pixels.end(),cbd_masks[i].begin(),cbd_masks[i].end()));
        CHECK(legacy_output.layers[i].exposure==(i?3.f:20.f));CHECK(legacy_output.layers[i].light_off==1.f);
    }
    std::ifstream photon_in(std::filesystem::u8path(photon_template.string()),std::ios::binary);
    const std::vector<uint8_t> photon_unchanged((std::istreambuf_iterator<char>(photon_in)),std::istreambuf_iterator<char>());photon_in.close();
    CHECK(photon_unchanged==photon);
    CHECK_THROWS(export_photon_v1_with_template(cbd_sl1.string(),photon_template.string(),photon_output.string()));
    CHECK_THROWS(export_photon_v1_with_template(sl1.string(),photon_template.string(),photon_refused.string()));
    CHECK_FALSE(boost::filesystem::exists(photon_refused.path()));
    CHECK_THROWS(export_photon_v1_with_template(cbd_sl1.string(),cbd_file.string(),photon_refused.string()));
    CHECK_FALSE(boost::filesystem::exists(photon_refused.path()));
    CHECK_FALSE(export_photon_v1_with_template(cbd_sl1.string(),photon_template.string(),photon_refused.string(),[](int n){return n<65;}));
    CHECK_FALSE(boost::filesystem::exists(photon_refused.path()));
    auto bad_legacy=photon;putfloat(bad_legacy,144,.05f);write(photon_template.string(),bad_legacy);
    CHECK_THROWS(export_photon_v1_with_template(cbd_sl1.string(),photon_template.string(),photon_refused.string()));
    CHECK_FALSE(boost::filesystem::exists(photon_refused.path()));
    bad_legacy=photon;putfloat(bad_legacy,148,4.f);write(photon_template.string(),bad_legacy);
    CHECK_THROWS(export_photon_v1_with_template(cbd_sl1.string(),photon_template.string(),photon_refused.string()));
    CHECK_FALSE(boost::filesystem::exists(photon_refused.path()));
    CHECK((encode_cbddlp_v2_exposure(std::vector<uint8_t>{0,0,255,255,0})==std::vector<uint8_t>{2,0x82,1}));
    CHECK((encode_cbddlp_v2_exposure(std::vector<uint8_t>(126,255))==std::vector<uint8_t>{0xfd,0x81}));
    CHECK_THROWS(encode_cbddlp_v2_exposure(std::vector<uint8_t>{0,1,255}));
}

// convex_hull_2d does not clip geometry below the bed, so these cases avoid
// sinking transforms.
TEST_CASE("A part's 2D convex hull is its footprint projected onto the bed", "[Model]")
{
    Model model;
    ModelObject* object = model.add_object();
    // Keep the cube's raw coordinates ([0,20] on every axis): the default
    // add_volume re-centers the geometry, which would move the footprint.
    object->add_volume(make_cube(20, 20, 20), ModelVolumeType::MODEL_PART, false);

    SECTION("identity transform yields the 20 mm square") {
        const Polygon hull   = object->convex_hull_2d(Geometry::Transformation{}.get_matrix());
        const BoundingBox bb = hull.bounding_box();
        CHECK(hull.size() == 4);
        CHECK(bb.min.x() == scaled(0.));
        CHECK(bb.min.y() == scaled(0.));
        CHECK(bb.max.x() == scaled(20.));
        CHECK(bb.max.y() == scaled(20.));
    }

    SECTION("scaling and offset move and grow the footprint") {
        Geometry::Transformation t;
        t.set_scaling_factor({2, 2, 2}); // cube now spans [0,40]
        t.set_offset({10, 5, 0});        // then shift +10 in X, +5 in Y

        const Polygon hull   = object->convex_hull_2d(t.get_matrix());
        const BoundingBox bb = hull.bounding_box();
        CHECK(hull.size() == 4);
        CHECK(bb.min.x() == scaled(10.));
        CHECK(bb.min.y() == scaled(5.));
        CHECK(bb.max.x() == scaled(50.));
        CHECK(bb.max.y() == scaled(45.));
    }
}

TEST_CASE("An object's raw mesh keeps the triangles of each part on its own vertices", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(30, 0, 0);
    object->add_volume(std::move(second), ModelVolumeType::MODEL_PART, false);

    // Two separate cubes stay two closed components, one around each cube.
    const std::vector<indexed_triangle_set> parts = its_split(object->raw_indexed_triangle_set());
    REQUIRE(parts.size() == 2);
    std::vector<double> min_x;
    for (const indexed_triangle_set &part : parts) {
        CHECK(part.indices.size() == 12);
        min_x.push_back(bounding_box(part).min.x());
    }
    std::sort(min_x.begin(), min_x.end());
    CHECK_THAT(min_x.front(), Catch::Matchers::WithinAbs(0., 1e-4));
    CHECK_THAT(min_x.back(), Catch::Matchers::WithinAbs(30., 1e-4));
}

TEST_CASE("An instance added from another's scale, rotation and mirror matches it", "[Model]")
{
    // Add instance and Fill bed copy an instance this way.
    const int case_idx = GENERATE(0, 1);
    Transform3d trafo = Transform3d::Identity();
    if (case_idx == 0)
        trafo.linear() = Eigen::AngleAxisd(0.5 * PI, Vec3d::UnitZ()).toRotationMatrix() * Vec3d(-1., 1., 1.).asDiagonal();
    else
        trafo.linear() << 4.4408921e-16,   0.819152044,    0.573576436,
                          1.0,            -4.4408921e-16, -1.11022302e-16,
                         -5.55111512e-17, -0.573576436,    0.819152044;
    CAPTURE(case_idx);

    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(10, 20, 30));
    ModelInstance *original = object->add_instance();
    original->set_transformation(Geometry::Transformation(trafo));
    const ModelInstance *copy = object->add_instance(original->get_offset(), original->get_scaling_factor(),
                                                     original->get_rotation(), original->get_mirror());
    CHECK(copy->get_matrix().linear().isApprox(original->get_matrix().linear(), 1e-9));
}

namespace {

// A flat triangle first, then a cube for each offset, all in one mesh.
TriangleMesh flat_triangle_then_cubes(const std::vector<double> &cube_offsets)
{
    indexed_triangle_set its;
    its.vertices = {{-20.f, 0.f, 0.f}, {-10.f, 0.f, 0.f}, {-15.f, 5.f, 0.f}};
    its.indices  = {{0, 1, 2}};
    for (double offset : cube_offsets) {
        TriangleMesh cube = make_cube(10, 10, 10);
        cube.translate(float(offset), 0.f, 0.f);
        its_merge(its, cube.its);
    }
    return TriangleMesh(its);
}

} // namespace

TEST_CASE("Splitting a part drops pieces enclosing no volume and keeps the part itself", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(flat_triangle_then_cubes({0., 30.}), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume->is_splittable());

    CHECK(volume->split(1, false) == 2);
    REQUIRE(object->volumes.size() == 2);
    CHECK(std::find(object->volumes.begin(), object->volumes.end(), volume) != object->volumes.end());
    for (const ModelVolume *part : object->volumes) {
        CHECK(part->mesh().facets_count() == 12);
        CHECK_FALSE(part->is_splittable());
    }
}

TEST_CASE("Splitting a part with a single solid piece keeps just that piece", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(flat_triangle_then_cubes({0.}), ModelVolumeType::MODEL_PART, false);

    CHECK(volume->split(1, false) == 1);
    REQUIRE(object->volumes.size() == 1);
    CHECK(object->volumes.front() == volume);
    CHECK(volume->mesh().facets_count() == 12);
}

TEST_CASE("Splitting a part made only of pieces enclosing no volume leaves it whole", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    indexed_triangle_set its;
    its.vertices = {{0.f, 0.f, 0.f}, {10.f, 0.f, 0.f}, {5.f, 5.f, 0.f}, {20.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {25.f, 5.f, 0.f}};
    its.indices  = {{0, 1, 2}, {3, 4, 5}};
    ModelVolume *volume = object->add_volume(TriangleMesh(its), ModelVolumeType::MODEL_PART, false);

    CHECK(volume->split(1, false) == 1);
    REQUIRE(object->volumes.size() == 1);
    CHECK(object->volumes.front() == volume);
    CHECK(volume->mesh().facets_count() == 2);
}

TEST_CASE("Replacing a part's mesh updates whether it can be split", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh two_cubes = make_cube(10, 10, 10);
    TriangleMesh second    = make_cube(10, 10, 10);
    second.translate(30.f, 0.f, 0.f);
    two_cubes.merge(second);
    ModelVolume *volume = object->add_volume(std::move(two_cubes), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume->is_splittable());

    volume->set_mesh(make_cube(10, 10, 10));
    CHECK_FALSE(volume->is_splittable());
}

TEST_CASE("Repairing a part replaces its mesh only when the repair changes it", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh flipped = make_cube(10, 10, 10);
    std::swap(flipped.its.indices.front()[1], flipped.its.indices.front()[2]);
    ModelVolume *broken = object->add_volume(std::move(flipped), ModelVolumeType::MODEL_PART, false);
    TriangleMesh cube = make_cube(10, 10, 10);
    cube.translate(30.f, 0.f, 0.f);
    ModelVolume *valid = object->add_volume(std::move(cube), ModelVolumeType::MODEL_PART, false);
    const ObjectID broken_id = broken->id();
    const ObjectID valid_id  = valid->id();

    MeshRepairStats stats;
    REQUIRE(broken->repair(false, &stats));
    CHECK(stats.modified);
    CHECK(broken->id() != broken_id);
    CHECK_THAT(its_volume(broken->mesh().its), Catch::Matchers::WithinRel(1000., 1e-6));
    CHECK_FALSE(broken->get_convex_hull().empty());

    REQUIRE(valid->repair(false, &stats));
    CHECK_FALSE(stats.modified);
    CHECK(valid->id() == valid_id);
}

TEST_CASE("ModelObject SLA support point edit helpers keep ownership state consistent", "[Model][SLA]")
{
    Model model;
    ModelObject* object = model.add_object();

    CHECK(object->sla_points_status == sla::PointsStatus::NoPoints);
    CHECK(object->sla_support_points.empty());

    const sla::SupportPoint first(Vec3f(1.f, 2.f, 3.f), 0.4f, false);
    object->add_sla_support_point(first);
    REQUIRE(object->sla_support_points.size() == 1);
    CHECK(object->sla_support_points.front() == first);
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);

    const sla::SupportPoint moved(Vec3f(4.f, 5.f, 6.f), 0.6f, true);
    CHECK(object->update_sla_support_point(0, moved));
    CHECK(object->sla_support_points.front() == moved);
    CHECK_FALSE(object->update_sla_support_point(1, first));

    const sla::SupportPoint second(Vec3f(7.f, 8.f, 9.f), 0.3f, false);
    object->replace_sla_support_points({ moved, second });
    REQUIRE(object->sla_support_points.size() == 2);
    CHECK(object->sla_support_points[0] == moved);
    CHECK(object->sla_support_points[1] == second);

    CHECK(object->erase_sla_support_point(0));
    REQUIRE(object->sla_support_points.size() == 1);
    CHECK(object->sla_support_points.front() == second);
    CHECK_FALSE(object->erase_sla_support_point(1));

    object->clear_sla_support_points();
    CHECK(object->sla_support_points.empty());
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);
}

TEST_CASE("ModelObject SLA support point snapshots preserve edits independently", "[Model][SLA]")
{
    Model model;
    ModelObject* object = model.add_object();
    const ObjectID original_id = object->id();
    const sla::SupportPoint first(Vec3f(1.f, 2.f, 3.f), 0.4f, false);
    const sla::SupportPoint moved(Vec3f(4.f, 5.f, 6.f), 0.6f, true);
    const sla::SupportPoint second(Vec3f(7.f, 8.f, 9.f), 0.3f, false);
    object->add_sla_support_point(first);
    object->add_sla_support_point(second);
    const Model before(model);

    REQUIRE(object->update_sla_support_point(0, moved));
    REQUIRE(object->erase_sla_support_point(1));
    const Model after(model);

    REQUIRE(before.objects.size() == 1);
    REQUIRE(before.objects.front()->sla_support_points.size() == 2);
    CHECK(before.objects.front()->sla_support_points[0] == first);
    CHECK(before.objects.front()->sla_support_points[1] == second);

    model = before;
    object = model.objects.front();
    CHECK(object->id() == original_id);
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);
    REQUIRE(object->sla_support_points.size() == 2);
    CHECK(object->sla_support_points[0] == first);
    CHECK(object->sla_support_points[1] == second);

    model = after;
    object = model.objects.front();
    CHECK(object->id() == original_id);
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);
    REQUIRE(object->sla_support_points.size() == 1);
    CHECK(object->sla_support_points.front() == moved);

    object->clear_sla_support_points();
    CHECK(object->sla_support_points.empty());
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);
    REQUIRE(after.objects.front()->sla_support_points.size() == 1);
    CHECK(after.objects.front()->sla_support_points.front() == moved);
}


TEST_CASE("SLA open internal lattice is clipped into the real hollow cavity and layer sections", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,20);
    sla::HollowingConfig cfg{1.5,.3,.5};
    auto plain=sla::generate_interior(cube,cfg);
    REQUIRE(plain);
    const double plain_volume=std::abs(double(its_volume(sla::get_mesh(*plain))));
    REQUIRE(plain_volume>0.);
    CHECK(sla::get_distance(Vec3f(10,10,10),*plain)<0.);
    cfg.lattice_enabled=true;cfg.lattice_pitch=8.;cfg.lattice_width=1.5;
    auto reinforced=sla::generate_interior(cube,cfg);
    REQUIRE(reinforced);
    const auto& mesh=sla::get_mesh(*reinforced);
    REQUIRE_FALSE(mesh.empty());
    CHECK(its_num_open_edges(mesh)==0);
    const double reinforced_volume=std::abs(double(its_volume(mesh)));
    CHECK(reinforced_volume>0.);
    CHECK(reinforced_volume<plain_volume);
    // Center struts have become solid; a true cell away from all struts
    // remains empty. The same SDF is used during native drilling.
    CHECK(sla::get_distance(Vec3f(10,10,10),*reinforced)>0.);
    CHECK(sla::get_distance(Vec3f(6,6,6),*reinforced)<0.);
    const auto bb=bounding_box(mesh);
    CHECK(bb.min.x()>0.f);CHECK(bb.max.x()<20.f);
    cfg.lattice_pitch=6.;cfg.lattice_width=3.;
    CHECK_THROWS(sla::generate_interior(cube,cfg));

    Model model;
    auto* object=model.add_object();
    object->add_volume(TriangleMesh(cube),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(10.,10.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;
    options.hollowing_enable.value=true;options.hollowing_min_thickness.value=1.5;
    options.hollowing_quality.value=.3;options.hollowing_closing_distance.value=.5;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    REQUIRE_FALSE(options.hollowing_lattice_enable.value);
    SLAPrint print;
    auto slice=[&] {
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;task.to_object_step=slaposSliceSupports;print.set_task(task);
        print.process();print.finalize();
        REQUIRE(print.objects().size()==1);
        REQUIRE(print.is_step_done(slaposObjectSlice));
        double area=0.;
        for(const auto& record:print.objects().front()->get_slice_index())
            for(const auto& p:record.get_slice(soModel))area+=p.area();
        const double cavity=std::abs(double(its_volume(print.objects().front()->hollowed_interior_mesh())));
        REQUIRE(cavity>0.);
        return std::make_pair(area,cavity);
    };
    const auto baseline=slice();
    object->config.set_key_value("hollowing_lattice_enable",new ConfigOptionBool(true));
    object->config.set_key_value("hollowing_lattice_pitch",new ConfigOptionFloat(8.));
    object->config.set_key_value("hollowing_lattice_width",new ConfigOptionFloat(1.5));
    const auto with_grid=slice();
    CHECK(with_grid.first>baseline.first);
    CHECK(with_grid.second<baseline.second);
    object->config.set_key_value("hollowing_lattice_enable",new ConfigOptionBool(false));
    const auto restored=slice();
    CHECK(restored.first==Catch::Approx(baseline.first));
    CHECK(restored.second==Catch::Approx(baseline.second));
}

TEST_CASE("SLA main cavity option keeps the largest actual cavity and fills other regions", "[Model][SLA]")
{
    auto large=make_cube(20,20,20);
    auto minor_cube=make_cube(12,12,12);
    minor_cube.translate(25.f,0.f,0.f);
    TriangleMesh combined=large;
    combined.merge(minor_cube);
    sla::HollowingConfig hollow{1.5,.3,.5};
    auto all=sla::generate_interior(combined,hollow);
    REQUIRE(all);
    const auto parts=its_split(sla::get_mesh(*all));
    REQUIRE(parts.size()==2);
    const double largest=std::max(std::abs(double(its_volume(parts[0]))),std::abs(double(its_volume(parts[1]))));
    REQUIRE(largest>0.);
    CHECK(sla::get_distance(Vec3f(10,10,10),*all)<0.);
    CHECK(sla::get_distance(Vec3f(31,6,6),*all)<0.);
    hollow.keep_largest_cavity=true;
    auto main=sla::generate_interior(combined,hollow);
    REQUIRE(main);
    const auto& retained=sla::get_mesh(*main);
    REQUIRE(its_number_of_patches(retained)==1);
    CHECK(std::abs(double(its_volume(retained)))==Catch::Approx(largest).epsilon(.001));
    CHECK(bounding_box(retained).max.x()<20.);
    CHECK(sla::get_distance(Vec3f(10,10,10),*main)<0.);
    CHECK(sla::get_distance(Vec3f(31,6,6),*main)>0.);
    // A single cavity must keep the same physical boundary without regridding.
    hollow.keep_largest_cavity=false;
    auto single=sla::generate_interior(large,hollow);
    REQUIRE(single);
    hollow.keep_largest_cavity=true;
    auto single_main=sla::generate_interior(large,hollow);
    REQUIRE(single_main);
    CHECK(std::abs(double(its_volume(sla::get_mesh(*single_main))))==
        Catch::Approx(std::abs(double(its_volume(sla::get_mesh(*single))))).epsilon(.001));

    Model model;
    auto* object=model.add_object();
    object->add_volume(std::move(combined),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(10.,10.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;options.pad_enable.value=false;
    options.hollowing_enable.value=true;
    options.hollowing_min_thickness.value=1.5;options.hollowing_quality.value=.3;
    options.hollowing_closing_distance.value=.5;options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    REQUIRE_FALSE(options.hollowing_keep_largest_cavity.value);
    SLAPrint print;
    auto slice=[&] {
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;task.to_object_step=slaposSliceSupports;print.set_task(task);
        print.process();print.finalize();
        REQUIRE(print.objects().size()==1);
        REQUIRE(print.is_step_done(slaposObjectSlice));
        double area=0.;size_t max_holes=0;
        for(const auto& layer:print.objects().front()->get_slice_index()) {
            size_t holes=0;
            for(const auto& polygon:layer.get_slice(soModel)){area+=polygon.area();holes+=polygon.holes.size();}
            max_holes=std::max(max_holes,holes);
        }
        return std::make_pair(area,max_holes);
    };
    const auto all_slices=slice();
    REQUIRE(all_slices.second==2);
    object->config.set_key_value("hollowing_keep_largest_cavity",new ConfigOptionBool(true));
    const auto main_slices=slice();
    CHECK(main_slices.second==1);
    CHECK(main_slices.first>all_slices.first);
    CHECK(its_number_of_patches(print.objects().front()->hollowed_interior_mesh())==1);
    object->config.set_key_value("hollowing_keep_largest_cavity",new ConfigOptionBool(false));
    const auto restored=slice();
    CHECK(restored.second==2);
    CHECK(restored.first==Catch::Approx(all_slices.first));
}

TEST_CASE("Native SLA updates model slices when drain holes or hollowing change", "[Model][SLA]")
{
    Model model;
    auto *object = model.add_object();
    object->add_volume(make_cube(20, 20, 20), ModelVolumeType::MODEL_PART, false);
    object->add_instance();

    SLAFullPrintConfig options;
    options.printer_technology.value = ptSLA;
    options.supports_enable.value = false;
    options.pad_enable.value = false;
    options.hollowing_enable.value = false;
    options.layer_height.value = 0.5;
    options.initial_layer_height.value = 0.5;
    options.absolute_correction.value = 0.;
    options.elefant_foot_compensation.value = 0.;
    SLAPrint print;
    auto process = [&] {
        // SLAFullPrintConfig has four StaticPrintConfig base subobjects.
        // The virtual key/option accessors on this base still expose the full preset.
        print.apply(model, DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;
        task.to_object_step = slaposSliceSupports;
        print.set_task(task);
        print.process();
        print.finalize();
        REQUIRE(print.objects().size() == 1);
        REQUIRE(print.is_step_done(slaposObjectSlice));
        REQUIRE_FALSE(print.objects().front()->get_slice_index().empty());
    };
    auto area_sum = [&] {
        double area = 0.;
        for (const auto &layer : print.objects().front()->get_slice_index())
            for (const auto &polygon : layer.get_slice(soModel))
                area += polygon.area();
        return area;
    };

    process();
    const double solid = area_sum();
    REQUIRE(solid > 0.);
    object->sla_drain_holes.emplace_back(Vec3f(10.f, 10.f, 0.f),
                                         Vec3f(0.f, 0.f, 1.f), 2.f, 8.f);
    process();
    CHECK(area_sum() < solid);
    const auto drilled=print.objects().front()->drain_core_report();
    REQUIRE(drilled.evaluated);REQUIRE(drilled.holes.size()==1);
    CHECK(drilled.holes.front().sampled_layers>0);CHECK(drilled.holes.front().original_shell_layers>0);
    CHECK(drilled.holes.front().original_core_mm3>20.);CHECK(drilled.holes.front().model_residual_mm3==Catch::Approx(0.).margin(.001));
    CHECK(drilled.holes.front().support_residual_mm3==Catch::Approx(0.).margin(.001));
    const auto& drilled_hole=drilled.holes.front();CHECK(drilled_hole.samples.size()==drilled_hole.sampled_layers);
    CHECK(drilled_hole.model_peak.slice_record==0);CHECK(drilled_hole.support_peak.slice_record==0);
    REQUIRE_FALSE(drilled_hole.samples.empty());CHECK(drilled_hole.samples.front().slice_record>0);

    object->sla_drain_holes.clear();
    process();
    CHECK(area_sum() == Catch::Approx(solid));

    options.hollowing_enable.value = true;
    options.hollowing_min_thickness.value = 2.;
    process();
    REQUIRE_FALSE(print.objects().front()->hollowed_interior_mesh().empty());
    const double hollow = area_sum();
    CHECK(hollow > 0.);
    CHECK(hollow < solid);

    object->sla_drain_holes.emplace_back(Vec3f(10.f, 10.f, 0.f),
                                         Vec3f(0.f, 0.f, 1.f), 2.f, 8.f);
    process();
    CHECK(area_sum() < hollow);
    object->sla_drain_holes.clear();
    options.hollowing_enable.value = false;
    process();
    CHECK(area_sum() == Catch::Approx(solid));

    // A pad can be regenerated independently even with supports off.
    options.pad_enable.value = true;
    options.pad_around_object.value = true;
    options.pad_around_object_everywhere.value = true;
    process();
    REQUIRE(print.is_step_done(slaposPad));
    CHECK_FALSE(print.objects().front()->pad_mesh().empty());
    const auto has_support_slices = [&] {
        const auto &index = print.objects().front()->get_slice_index();
        return std::any_of(index.begin(), index.end(), [](const auto &record) {
            return !record.get_slice(soSupport).empty();
        });
    };
    REQUIRE(has_support_slices());
    options.pad_enable.value = false;
    process();
    CHECK(print.objects().front()->pad_mesh().empty());
    CHECK_FALSE(has_support_slices());
}


TEST_CASE("SLA printer preset transition has no FDM extruder variant options", "[Model][SLA]")
{
    PresetBundle bundle;
    bundle.printers.select_preset(0);
    REQUIRE(bundle.printers.get_edited_preset().printer_technology() == ptFFF);
    REQUIRE(bundle.printers.get_edited_preset().config.option("extruder_type") != nullptr);

    // This is the fallback resin preset used by the workspace selector.
    // It is intentionally not populated with artificial FDM values.
    bundle.printers.select_preset(1);
    bundle.update_compatible(PresetSelectCompatibleType::Always, PresetSelectCompatibleType::Always);
    const auto &resin = bundle.printers.get_edited_preset();
    REQUIRE(resin.printer_technology() == ptSLA);
    CHECK(resin.config.option("extruder_type") == nullptr);
    CHECK(resin.config.option("nozzle_diameter") == nullptr);
    CHECK(resin.config.option("printer_agent") == nullptr);
    CHECK(resin.config.option("single_extruder_multi_material") == nullptr);
    // The public filament-update hooks must be no-ops for a resin preset.
    // Keep private implementation details private and verify the user-visible state.
    const auto remembered_filaments = bundle.filament_presets;
    bundle.update_filament_count();
    bundle.update_multi_material_filament_presets();
    CHECK(bundle.filament_presets == remembered_filaments);
    CHECK(bundle.get_printer_extruder_count() == 1);
    const auto resin_config = bundle.full_config();
    CHECK(resin_config.opt_enum<PrinterTechnology>("printer_technology") == ptSLA);
    CHECK(resin_config.option("hollowing_enable") != nullptr);

    bundle.printers.select_preset(0);
    bundle.update_compatible(PresetSelectCompatibleType::Always, PresetSelectCompatibleType::Always);
    CHECK(bundle.printers.get_edited_preset().printer_technology() == ptFFF);
    CHECK(bundle.printers.get_edited_preset().config.option("extruder_type") != nullptr);
}


TEST_CASE("Prusa branching topology core routes a real Y shape and rejects unavailable paths", "[Model][SLA]")
{
    using namespace Slic3r::branchingtree;
    struct Recorder : Builder {
        bool allow=true,valid=true;size_t mergers=0,ground=0,bridges=0,rejected=0;
        int root=Node::ID_NONE;Vec3f merge=Vec3f::Zero();
        bool add_bridge(const Node&,const Node&) override {++bridges;return allow;}
        bool add_merger(const Node& a,const Node& b,const Node& n) override {
            if(allow){++mergers;merge=n.pos;CHECK(n.pos.z()<a.pos.z());CHECK(n.pos.z()<b.pos.z());}
            return allow;
        }
        bool add_ground_bridge(const Node& a,const Node& b) override {
            if(allow){++ground;root=a.id;CHECK(b.pos.z()==0.f);}return allow;
        }
        bool add_mesh_bridge(const Node&,const Node&) override {return false;}
        void report_unroutable(const Node&) override {++rejected;}
        bool is_valid() const override {return valid;}
    };
    Properties props;props.ground_level(0.).max_slope(PI/4.).max_branch_length(20.);
    const std::vector<Node> leaves{{Vec3f(-2,0,10),.5f},{Vec3f(2,0,10),.5f}};
    const std::vector<Node> bed{{Vec3f(0,0,0),.5f}};
    auto point=find_merge_pt(leaves[0].pos,leaves[1].pos,float(PI/4.));REQUIRE(point);
    CHECK(point->x()==Catch::Approx(0.).margin(1.e-5));CHECK(point->z()==Catch::Approx(8.).margin(1.e-5));
    auto vertical=find_merge_pt(Vec3f(1,1,5),Vec3f(1,1,7),float(PI/4.));REQUIRE(vertical);
    CHECK(vertical->isApprox(Vec3f(1,1,5),1.e-6f));
    CHECK_FALSE(find_merge_pt(Vec3f(1,1,5),Vec3f(1,1,5),float(PI/4.)));
    PointCloud cloud({},bed,leaves,props);Recorder actual;build_tree(cloud,actual);
    REQUIRE(actual.mergers==1);REQUIRE(actual.ground==1);CHECK(actual.rejected==0);
    CHECK(actual.merge.isApprox(Vec3f(0,0,8),1.e-4f));
    std::vector<int> mapped;
    traverse(cloud,size_t(actual.root),[&](const Node& node){const int leaf=cloud.get_leaf_id(node.id);if(leaf>=0)mapped.push_back(leaf);});
    std::sort(mapped.begin(),mapped.end());const std::vector<int> expected{0,1};CHECK(mapped==expected);
    CHECK(cloud.find(size_t(-1))==nullptr);
    PointCloud blocked({},bed,leaves,props);Recorder refusal;refusal.allow=false;build_tree(blocked,refusal);
    CHECK(refusal.mergers==0);CHECK(refusal.ground==0);CHECK(refusal.rejected==2);
    PointCloud canceled({},bed,leaves,props);Recorder stop;stop.valid=false;build_tree(canceled,stop);
    CHECK(stop.mergers==0);CHECK(stop.ground==0);CHECK(stop.rejected==0);
    Properties restricted;restricted.ground_level(0.).max_slope(PI/4.).max_branch_length(1.);
    PointCloud limited({},bed,leaves,restricted);Recorder no_long;build_tree(limited,no_long);
    CHECK(no_long.mergers==0);CHECK(no_long.ground==0);CHECK(no_long.rejected==2);
    const auto cube=make_cube(2,2,2);const auto samples=sample_mesh(cube.its,.5);
    REQUIRE_FALSE(samples.empty());for(const auto& n:samples)CHECK(n.pos.allFinite());
    CHECK_THROWS_AS(sample_mesh(cube.its,0.),std::runtime_error);
    CHECK_THROWS_AS(sample_mesh(make_cube(2000,2000,2000).its,.01),std::runtime_error);
    Properties invalid;invalid.max_branch_length(0.);
    CHECK_THROWS_AS((PointCloud({},bed,leaves,invalid)),std::runtime_error);
}

TEST_CASE("Native SLA object slicing mode uses the real winding rule and persists independent override", "[Model][SLA]")
{
    auto outer=make_cube(20,20,10);auto inner=make_cube(10,10,6);
    inner.translate(5.f,5.f,2.f);outer.merge(inner); // nested same-orientation closed shells
    Model model;auto* object=model.add_object();
    object->add_volume(std::move(outer),ModelVolumeType::MODEL_PART,false);object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;options.supports_enable.value=false;
    options.pad_enable.value=false;options.hollowing_enable.value=false;options.layer_height.value=.5;
    options.initial_layer_height.value=.5;options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;options.display_orientation.value=sladoLandscape;
    options.display_mirror_x.value=false;options.display_mirror_y.value=false;options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;options.slice_closing_radius.value=0.;options.slicing_mode.value=SlicingMode::Regular;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&]{
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;task.to_object_step=slaposObjectSlice;print.set_task(task);print.process();print.finalize();
        REQUIRE(print.objects().size()==1);REQUIRE(print.is_step_done(slaposObjectSlice));
        double total=0.;for(const auto& record:print.objects().front()->get_slice_index()){
            for(const auto& poly:record.get_slice(soModel))total+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
        }
        return total;
    };
    const double regular=process();REQUIRE(regular>0.);
    CHECK(print.objects().front()->config().slicing_mode.value==SlicingMode::Regular);
    object->config.set_key_value("slicing_mode",new ConfigOptionEnum<SlicingMode>(SlicingMode::EvenOdd));
    const double alternate=process();
    CHECK(print.objects().front()->config().slicing_mode.value==SlicingMode::EvenOdd);
    CHECK(alternate<regular-100.);
    CHECK(options.slicing_mode.value==SlicingMode::Regular); // only local override
    object->config.set_key_value("slicing_mode",new ConfigOptionEnum<SlicingMode>(SlicingMode::CloseHoles));
    CHECK(process()==Catch::Approx(regular));CHECK(print.objects().front()->config().slicing_mode.value==SlicingMode::CloseHoles);
    REQUIRE(object->config.erase("slicing_mode"));CHECK(process()==Catch::Approx(regular));
    CHECK(print.objects().front()->config().slicing_mode.value==SlicingMode::Regular);
    object->config.set_key_value("slicing_mode",new ConfigOptionEnum<SlicingMode>(SlicingMode::EvenOdd));
    ScopedSlic3rTemporaryDir temp("entropy_sla_slice_mode_3mf");model.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"native-mode.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionEnum<SlicingMode>>("slicing_mode");REQUIRE(saved);CHECK(saved->value==SlicingMode::EvenOdd);
    const auto legacy=(temp.path()/"legacy-mode.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionEnum<SlicingMode>>("slicing_mode");REQUIRE(old_saved);CHECK(old_saved->value==SlicingMode::EvenOdd);
}

TEST_CASE("Native SLA real modifier volumes filter automatic contacts and preserve manual contacts", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(40,20,10),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;options.supports_enable.value=true;
    options.support_object_elevation.value=5.;options.support_points_density_relative.value=100;
    options.pad_enable.value=false;options.hollowing_enable.value=false;options.layer_height.value=.5;
    options.initial_layer_height.value=.5;options.display_width.value=120.;options.display_height.value=80.;
    options.display_pixels_x.value=240;options.display_pixels_y.value=160;options.display_orientation.value=sladoLandscape;
    options.display_mirror_x.value=false;options.display_mirror_y.value=false;options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;options.slice_closing_radius.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&]{
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;task.to_object_step=slaposSupportPoints;print.set_task(task);print.process();print.finalize();
        REQUIRE(print.objects().size()==1);REQUIRE(print.is_step_done(slaposSupportPoints));
    };
    process();
    const auto baseline=print.objects().front()->get_support_points();REQUIRE(baseline.size()>1);
    const auto inv=print.objects().front()->trafo().inverse().cast<float>();
    float minx=std::numeric_limits<float>::infinity(),maxx=-minx;
    for(const auto& point:baseline){const Vec3f local=inv*point.pos;minx=std::min(minx,local.x());maxx=std::max(maxx,local.x());}
    REQUIRE(maxx-minx>1.f);const double split=(minx+maxx)*.5;
    const auto raw_box=object->raw_mesh_bounding_box();
    object->config.set_key_value("support_enforcers_only",new ConfigOptionBool(true));process();
    CHECK(print.objects().front()->config().support_enforcers_only.value);
    CHECK(print.objects().front()->get_support_points().empty());
    auto enforcer=make_cube(split-raw_box.min.x()+1.,raw_box.size().y()+2.,raw_box.size().z()+2.);
    enforcer.translate(float(raw_box.min.x()-1.),float(raw_box.min.y()-1.),float(raw_box.min.z()-1.));
    object->add_volume(std::move(enforcer),ModelVolumeType::SUPPORT_ENFORCER,false);process();
    auto check_enforced=[&]{
        const auto* printed=print.objects().front();
        const auto local_inverse=printed->trafo().inverse().cast<float>();
        const auto points=printed->get_support_points();REQUIRE_FALSE(points.empty());
        CHECK(points.size()<baseline.size());
        for(const auto& point:points)CHECK((local_inverse*point.pos).x()<=split+1.e-4);
        return points.size();
    };
    check_enforced(); // The sampler may select a different number of valid points on rerun.
    auto blocker=make_cube(raw_box.size().x()+2.,raw_box.size().y()+2.,raw_box.size().z()+2.);
    blocker.translate(float(raw_box.min.x()-1.),float(raw_box.min.y()-1.),float(raw_box.min.z()-1.));
    object->add_volume(std::move(blocker),ModelVolumeType::SUPPORT_BLOCKER,false);process();
    check_enforced();
    object->config.set_key_value("support_enforcers_only",new ConfigOptionBool(false));process();
    check_enforced(); // explicit enforcer overrides blocker
    REQUIRE(object->volumes.size()==3);object->delete_volume(2);process();
    const auto restored=print.objects().front()->get_support_points();REQUIRE(restored.size()>1);
    CHECK(std::any_of(restored.begin(),restored.end(),[&](const auto& point){return (inv*point.pos).x()>split+1.e-4;}));
    CHECK(std::any_of(restored.begin(),restored.end(),[&](const auto& point){return (inv*point.pos).x()<split-1.e-4;}));
    auto manual=baseline.back();for(const auto& point:baseline)if((inv*point.pos).x()>split+1.e-4){manual=point;break;}
    manual.pos=inv*manual.pos;REQUIRE(manual.pos.x()>split);
    object->sla_support_points={manual};object->sla_points_status=sla::PointsStatus::UserModified;
    object->config.set_key_value("support_enforcers_only",new ConfigOptionBool(true));process();
    REQUIRE(print.objects().front()->get_support_points().size()==1);
    CHECK((print.objects().front()->trafo().inverse().cast<float>()*print.objects().front()->get_support_points().front().pos).isApprox(manual.pos,1.e-5f));
    ScopedSlic3rTemporaryDir temp("entropy_sla_support_regions_3mf");model.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"native-regions.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionBool>("support_enforcers_only");REQUIRE(saved);CHECK(saved->value);
    REQUIRE(reopened.objects.front()->volumes.size()==2);CHECK(reopened.objects.front()->volumes[1]->is_support_enforcer());
    const auto legacy=(temp.path()/"legacy-regions.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionBool>("support_enforcers_only");REQUIRE(old_saved);CHECK(old_saved->value);
    REQUIRE(old.objects.front()->volumes.size()==2);CHECK(old.objects.front()->volumes[1]->is_support_enforcer());
}

TEST_CASE("Native SLA automatic supports and LCD archive are consistent across reslicing", "[Model][SLA]")
{
    Model model;
    auto *object = model.add_object();
    object->add_volume(make_cube(20, 20, 10), ModelVolumeType::MODEL_PART, false);
    object->add_instance()->set_offset(Vec3d(25., 25., 0.));

    SLAFullPrintConfig options;
    options.printer_technology.value = ptSLA;
    options.supports_enable.value = true;
    options.support_object_elevation.value = 5.;
    options.support_points_density_relative.value = 100;
    options.pad_enable.value = true;
    options.pad_around_object.value = false;
    options.hollowing_enable.value = false;
    options.layer_height.value = 0.5;
    options.initial_layer_height.value = 0.5;
    options.display_width.value = 100.;
    options.display_height.value = 80.;
    options.display_pixels_x.value = 200;
    options.display_pixels_y.value = 160;
    options.display_orientation.value = sladoLandscape;
    options.display_mirror_x.value = false;
    options.display_mirror_y.value = false;
    options.absolute_correction.value = 0.;
    options.elefant_foot_compensation.value = 0.;

    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    auto apply = [&] {
        print.apply(model, DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    };
    auto process = [&](int object_step = -1) {
        apply();
        PrintBase::TaskParams task;
        task.to_object_step = object_step;
        print.set_task(task);
        print.process();
        print.finalize();
        REQUIRE(print.objects().size() == 1);
    };

    // The support gizmo uses the partial object task. It must provide points
    // without treating the plate as ready for printing.
    process(slaposSupportPoints);
    REQUIRE(print.is_step_done(slaposSupportPoints));
    REQUIRE_FALSE(print.objects().front()->get_support_points().empty());
    CHECK_FALSE(print.finished());
    CHECK(print.exposure_layer_heights().empty());
    CHECK(print.exposure_layer(0).size() == 0);
    CHECK_FALSE(print.exposure_stack_ready());
    CHECK_THROWS_AS(print.island_report(), SlicingError);
    CHECK_THROWS_AS(print.print_report(), SlicingError);
    CHECK_THROWS_AS(print.geometry_components(), SlicingError);
    ScopedTemporaryFile premature(".sl1");
    CHECK_THROWS_AS(archive.export_print(premature.string(), print), Slic3r::SlicingError);
    CHECK_FALSE(boost::filesystem::exists(premature.path()));

    // Automatic placement, support tree, pad, merged layers and rasterization
    // must all complete using the same native SLAPrint entry point.
    process();
    REQUIRE(print.finished());
    REQUIRE(print.is_step_done(slaposSupportTree));
    REQUIRE_FALSE(print.objects().front()->support_mesh().empty());
    REQUIRE_FALSE(print.objects().front()->pad_mesh().empty());
    const auto &index = print.objects().front()->get_slice_index();
    REQUIRE(std::any_of(index.begin(), index.end(), [](const auto &record) {
        return !record.get_slice(soSupport).empty();
    }));
    REQUIRE_FALSE(print.print_layers().empty());
    const auto islands = print.island_report();
    CHECK(islands.checked_layers == print.print_layers().size());
    CHECK(islands.findings.size() <= islands.disconnected_regions);
    CHECK(islands.affected_layer_indices.size() == islands.affected_layers);
    for (size_t i : islands.affected_layer_indices)
        CHECK_FALSE(print.island_layer_polygons(i).empty());
    CHECK(std::all_of(islands.findings.begin(), islands.findings.end(), [&](const auto &f) {
        return f.layer < print.print_layers().size() && f.region.area_mm2 >= 0.01;
    }));

    // The report's model and support/pad volumes are real native
    // material estimates; no fabricated weight or cost is substituted.
    {
        const auto report=print.print_report();
        CHECK(report.layers.size()==print.print_layers().size());
        CHECK(report.model_volume_mm3>0.);
        CHECK(report.support_pad_volume_mm3>0.);
        const auto wall=print.objects().front()->wall_thickness_report(1.);
        CHECK(wall.evaluated);
        CHECK(wall.measured>0);
        CHECK(wall.measured+wall.uncertain==wall.samples);
        CHECK(report.disconnected_regions==islands.disconnected_regions);
        CHECK(report.affected_layers==islands.affected_layers);
        CHECK(report.disconnected_area_mm2==Catch::Approx(islands.disconnected_area_mm2));
        double volume=0.;
        for (const auto& layer:report.layers) volume+=layer.area_mm2*layer.thickness_mm;
        CHECK(volume==Catch::Approx(report.model_volume_mm3+report.support_pad_volume_mm3).margin(1e-3));
        ScopedTemporaryFile vectors(".zip");
        SLALaserVectorStackSummary summary;
        {
            Zipper zip(vectors.string(),Zipper::NO_COMPRESSION);
            summary=print.export_laser_vector_stack(zip,1.,30.,true);
            REQUIRE(summary.complete);zip.finalize();
        }
        REQUIRE(summary.layers==report.layers.size());
        struct VectorReader {mz_zip_archive zip{};~VectorReader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
        REQUIRE(open_zip_reader(&reader.zip,vectors.string()));
        REQUIRE(mz_zip_reader_get_num_files(&reader.zip)==summary.layers+2);
        auto read_text=[&](const std::string& name){
            const int id=mz_zip_reader_locate_file(&reader.zip,name.c_str(),nullptr,0);REQUIRE(id>=0);
            mz_zip_archive_file_stat st{};REQUIRE(mz_zip_reader_file_stat(&reader.zip,mz_uint(id),&st));
            std::string bytes(size_t(st.m_uncomp_size),'\0');
            REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip,mz_uint(id),bytes.data(),bytes.size(),0));return bytes;
        };
        double total_contour=0.,total_hatch=0.;size_t n_contour=0,n_hatch=0;
        for(size_t i=0;i<summary.layers;++i) {
            const double angle=i%2?120.:30.;
            const auto plan=print.laser_vector_layer(i,1.,angle);
            CHECK(plan.area_mm2==Catch::Approx(report.layers[i].area_mm2).margin(.0001));
            CHECK(plan.z_mm==Catch::Approx(report.layers[i].z_center_mm).margin(.0001));
            CHECK(read_text(sla_laser_vector_entry_name(i))==plan.csv());
            total_contour+=plan.contour_length_mm;total_hatch+=plan.hatch_length_mm;
            n_contour+=plan.contours.size();n_hatch+=plan.hatches.size();
        }
        CHECK(summary.contour_length_mm==Catch::Approx(total_contour));
        CHECK(summary.hatch_length_mm==Catch::Approx(total_hatch));
        CHECK(summary.contour_segments==n_contour);CHECK(summary.hatch_segments==n_hatch);
        CHECK(read_text("manifest.csv").find("contour_segments,hatch_segments")!=std::string::npos);
        CHECK(read_text("README.txt").find("NOT A PRINTER JOB")!=std::string::npos);
        // Optional first-layer geometric repetition counts only actual
        // coordinate lengths; no duplicate segments or machine instructions.
        REQUIRE(summary.layers>1);
        const auto first_original=print.laser_vector_layer(0,1.,30.);
        const auto first_weighted=print.laser_vector_layer(0,1.,30.,false,1,.4,false,100.,0.,3);
        CHECK(first_weighted.geometry_passes==3);CHECK(first_weighted.first_layer_passes_requested==3);
        CHECK(first_weighted.contours.size()==first_original.contours.size());
        CHECK(first_weighted.hatches.size()==first_original.hatches.size());
        CHECK(first_weighted.contour_length_mm==first_original.contour_length_mm);
        CHECK(first_weighted.hatch_length_mm==first_original.hatch_length_mm);
        CHECK(first_weighted.weighted_contour_length_mm()==Catch::Approx(first_original.contour_length_mm*3.));
        CHECK(first_weighted.weighted_fill_length_mm()==Catch::Approx(first_original.hatch_length_mm*3.));
        CHECK(print.laser_vector_layer(1,1.,120.,false,1,.4,false,100.,0.,3).geometry_passes==1);
        CHECK_THROWS_AS(print.laser_vector_layer(0,1.,30.,false,1,.4,false,100.,0.,0),SlicingError);
        CHECK_THROWS_AS(print.laser_vector_layer(0,1.,30.,false,1,.4,false,100.,0.,11),SlicingError);
        ScopedTemporaryFile repeated(".zip");
        SLALaserVectorStackSummary repeated_summary;
        {
            Zipper zip(repeated.string(),Zipper::NO_COMPRESSION);
            repeated_summary=print.export_laser_vector_stack(zip,1.,30.,true,{},false,1,.4,false,100.,0.,3);
            REQUIRE(repeated_summary.complete);zip.finalize();
        }
        CHECK(repeated_summary.layers==summary.layers);
        CHECK(repeated_summary.contour_segments==summary.contour_segments);CHECK(repeated_summary.hatch_segments==summary.hatch_segments);
        CHECK(repeated_summary.contour_length_mm==Catch::Approx(summary.contour_length_mm));
        CHECK(repeated_summary.hatch_length_mm==Catch::Approx(summary.hatch_length_mm));
        CHECK(repeated_summary.weighted_contour_length_mm==Catch::Approx(summary.contour_length_mm+2.*first_original.contour_length_mm));
        CHECK(repeated_summary.weighted_fill_length_mm==Catch::Approx(summary.hatch_length_mm+2.*first_original.hatch_length_mm));
        {
            VectorReader repeated_reader;REQUIRE(open_zip_reader(&repeated_reader.zip,repeated.string()));
            REQUIRE(mz_zip_reader_get_num_files(&repeated_reader.zip)==summary.layers+2);
            auto repeat_text=[&](const std::string& name){
                const int id=mz_zip_reader_locate_file(&repeated_reader.zip,name.c_str(),nullptr,0);REQUIRE(id>=0);
                mz_zip_archive_file_stat st{};REQUIRE(mz_zip_reader_file_stat(&repeated_reader.zip,mz_uint(id),&st));
                std::string bytes(size_t(st.m_uncomp_size),'\0');
                REQUIRE(mz_zip_reader_extract_to_mem(&repeated_reader.zip,mz_uint(id),bytes.data(),bytes.size(),0));return bytes;
            };
            CHECK(repeat_text("manifest.csv").find("geometry_passes,weighted_contour_length_mm,weighted_fill_length_mm")!=std::string::npos);
            for(size_t i=0;i<summary.layers;++i){
                const auto plan=print.laser_vector_layer(i,1.,i%2?120.:30.,false,1,.4,false,100.,0.,3);
                CHECK(repeat_text(sla_laser_vector_entry_name(i))==plan.csv());
            }
        }

        ScopedTemporaryFile canceled(".zip");
        {
            Zipper zip(canceled.string(),Zipper::NO_COMPRESSION);
            const auto partial=print.export_laser_vector_stack(zip,1.,30.,true,[](size_t done,size_t){return done<1;});
            CHECK_FALSE(partial.complete);CHECK(partial.layers==1);
        }

    }

    // Separate, native model/support/pad geometry must retain its common
    // origin. Reconstructing a combined file must not add or drop triangles.
    {
        const auto components = print.geometry_components();
        REQUIRE_FALSE(components.model.empty());
        REQUIRE_FALSE(components.supports.empty());
        REQUIRE_FALSE(components.pad.empty());
        const auto combined = components.combined(true, true, true);
        CHECK(combined.facets_count() == components.model.facets_count() +
              components.supports.facets_count() + components.pad.facets_count());
        CHECK(combined.bounding_box().min.z() == Catch::Approx(0.).margin(1e-5));
        CHECK(components.model.bounding_box().min.z() > 0.);
        CHECK(components.combined(false, true, true).facets_count() ==
              components.supports.facets_count() + components.pad.facets_count());
        ScopedTemporaryFile zipfile(".zip");
        {
            Zipper zip(zipfile.string(), Zipper::NO_COMPRESSION);
            REQUIRE_NOTHROW(print.export_geometry_components(zip));
            zip.finalize();
        }
        struct Reader {
            mz_zip_archive zip{};
            ~Reader() { if (zip.m_pState) close_zip_reader(&zip); }
        } reader;
        REQUIRE(open_zip_reader(&reader.zip, zipfile.string()));
        REQUIRE(mz_zip_reader_get_num_files(&reader.zip) == 4);
        auto check_stl = [&](const char* name, const TriangleMesh& mesh) {
            const int idx = mz_zip_reader_locate_file(&reader.zip, name, nullptr, 0);
            REQUIRE(idx >= 0);
            mz_zip_archive_file_stat stat{};
            REQUIRE(mz_zip_reader_file_stat(&reader.zip, mz_uint(idx), &stat));
            REQUIRE(stat.m_uncomp_size == 84 + mesh.facets_count() * 50);
            std::vector<uint8_t> bytes(size_t(stat.m_uncomp_size), 0);
            REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip, mz_uint(idx), bytes.data(), bytes.size(), 0));
            const uint32_t facets = uint32_t(bytes[80]) | uint32_t(bytes[81]) << 8 |
                                    uint32_t(bytes[82]) << 16 | uint32_t(bytes[83]) << 24;
            CHECK(facets == mesh.facets_count());
        };
        check_stl("model.stl", components.model);
        check_stl("supports.stl", components.supports);
        check_stl("pad.stl", components.pad);
        CHECK(mz_zip_reader_locate_file(&reader.zip, "README.txt", nullptr, 0) >= 0);
    }

    // Write an actual SL1 archive, check its metadata and every PNG's pixel
    // dimensions, and ensure that at least one exposure pixel is nonzero.
    auto check_archive = [&](int width, int height) {
        ScopedTemporaryFile tmp(".sl1");
        REQUIRE_NOTHROW(archive.export_print(tmp.string(), print, "lcd_test"));
        struct Reader {
            mz_zip_archive zip{};
            ~Reader() { if (zip.m_pState) close_zip_reader(&zip); }
        } reader;
        REQUIRE(open_zip_reader(&reader.zip, tmp.string()));
        const auto count = print.print_layers().size();
        const auto layers = print.exposure_layer_heights();
        REQUIRE(layers.size() == count);
        REQUIRE_FALSE(layers.empty());
        CHECK(layers.front() == Catch::Approx(0.25));
        CHECK(std::is_sorted(layers.begin(), layers.end()));
        CHECK(print.exposure_layer(count).size() == 0);
        REQUIRE(mz_zip_reader_get_num_files(&reader.zip) == count + 2);
        REQUIRE(mz_zip_reader_locate_file(&reader.zip, "config.ini", nullptr, 0) >= 0);
        REQUIRE(mz_zip_reader_locate_file(&reader.zip, "prusaslicer.ini", nullptr, 0) >= 0);
        size_t png_count = 0;
        bool exposes_pixels = false;
        for (mz_uint i = 0; i < mz_zip_reader_get_num_files(&reader.zip); ++i) {
            mz_zip_archive_file_stat stat{};
            REQUIRE(mz_zip_reader_file_stat(&reader.zip, i, &stat));
            const std::string name(stat.m_filename);
            if (name.size() < 4 || name.substr(name.size() - 4) != ".png")
                continue;
            REQUIRE(stat.m_uncomp_size > 0);
            std::vector<uint8_t> bytes(size_t(stat.m_uncomp_size), 0);
            REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip, i, bytes.data(), bytes.size(), 0));
            // Preview must return the exact byte-for-byte exported exposure,
            // not an independently re-rendered polygon image.
            const auto exposure = print.exposure_layer(png_count);
            REQUIRE(exposure.size() == bytes.size());
            CHECK(std::equal(bytes.begin(), bytes.end(), static_cast<const uint8_t*>(exposure.data())));
            png::ImageGreyscale img{};
            REQUIRE(png::decode_png(png::ReadBuf{bytes.data(), bytes.size()}, img));
            CHECK(img.cols == size_t(width));
            CHECK(img.rows == size_t(height));
            exposes_pixels = exposes_pixels || std::any_of(img.buf.begin(), img.buf.end(), [](uint8_t px) { return px > 0; });
            ++png_count;
        }
        CHECK(png_count == count);
        CHECK(exposes_pixels);
        size_t checked=0;
        const auto inspected=inspect_sl1_archive(tmp.string(),{},[&](size_t i,const std::vector<uint8_t>& bytes) {
            CHECK(i==checked++);
            const auto exposure=print.exposure_layer(i);
            REQUIRE(exposure.size()==bytes.size());
            CHECK(std::equal(bytes.begin(),bytes.end(),static_cast<const uint8_t*>(exposure.data())));
        });
        CHECK_FALSE(inspected.canceled);
        CHECK(inspected.checked_layers==count);
        CHECK(inspected.expected_layers==count);
        CHECK(inspected.width==size_t(width));CHECK(inspected.height==size_t(height));
        CHECK(inspected.exposure_seconds==Catch::Approx(print.material_config().exposure_time.getFloat()));
        CHECK(inspected.initial_exposure_seconds==Catch::Approx(print.material_config().initial_exposure_time.getFloat()));
        CHECK(inspected.layer_height==Catch::Approx(print.default_object_config().layer_height.getFloat()));
        CHECK(inspected.portrait==(options.display_orientation.value==sladoPortrait));
        CHECK(inspected.mirror_x==options.display_mirror_x.value);
        CHECK(inspected.mirror_y==options.display_mirror_y.value);
        CHECK(inspected.white_pixels+inspected.gray_pixels>0);
    };
    check_archive(200, 160);

    // The independent LCD analysis ZIP must contain the native raster bytes,
    // the layer-height manifest and the explicit non-firmware-format notice.
    {
        REQUIRE(print.exposure_stack_ready());
        ScopedTemporaryFile stack_file(".zip");
        {
            Zipper zip(stack_file.string(), Zipper::NO_COMPRESSION);
            REQUIRE_NOTHROW(print.export_exposure_stack(zip));
            zip.finalize();
        }
        struct Reader {
            mz_zip_archive zip{};
            ~Reader() { if (zip.m_pState) close_zip_reader(&zip); }
        } reader;
        REQUIRE(open_zip_reader(&reader.zip, stack_file.string()));
        const size_t count = print.print_layers().size();
        REQUIRE(mz_zip_reader_get_num_files(&reader.zip) == count + 2);
        REQUIRE(mz_zip_reader_locate_file(&reader.zip, "layers.csv", nullptr, 0) >= 0);
        REQUIRE(mz_zip_reader_locate_file(&reader.zip, "README.txt", nullptr, 0) >= 0);
        size_t manifest_size = 0;
        auto* manifest = mz_zip_reader_extract_file_to_heap(&reader.zip, "layers.csv", &manifest_size, 0);
        REQUIRE(manifest != nullptr);
        const std::string csv(static_cast<const char*>(manifest), manifest_size);
        mz_free(manifest);
        CHECK(csv.find("layer,z_center_mm,thickness_mm,estimated_cycle_seconds,image") == 0);
        CHECK(csv.find("layers/000001.png") != std::string::npos);
        for (size_t i=0; i<count; ++i) {
            char name[64];
            std::snprintf(name, sizeof(name), "layers/%06u.png", unsigned(i+1));
            const int index = mz_zip_reader_locate_file(&reader.zip, name, nullptr, 0);
            REQUIRE(index >= 0);
            const auto image = print.exposure_layer(i);
            std::vector<uint8_t> bytes(image.size());
            REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip, mz_uint(index), bytes.data(), bytes.size(), 0));
            CHECK(std::equal(bytes.begin(), bytes.end(), static_cast<const uint8_t*>(image.data())));
        }
    }

    // Changing only a metadata-only printer bound must still retain the
    // completed image stack without reslicing.
    options.printable_height.value += 10.;
    apply();
    REQUIRE(print.finished());
    REQUIRE(archive.has_complete_layers(print.print_layers().size()));
    check_archive(200, 160);

    // Unlike the old two-value ignored setting, resin speed now directly
    // affects the layer-cycle estimate. It must invalidate the stale
    // statistics and update the actual archive, but must not move or alter
    // any model or support geometry or the generated exposure pixels.
    const auto source_model_stamp=print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp;
    const auto source_support_stamp=print.objects().front()->step_state_with_timestamp(slaposSupportTree).timestamp;
    const double source_time=print.print_statistics().estimated_print_time;
    std::vector<std::vector<uint8_t>> before_speed;
    for(size_t i=0;i<print.print_layers().size();++i){
        const auto e=print.exposure_layer(i);
        const auto* first=static_cast<const uint8_t*>(e.data());
        REQUIRE(first);REQUIRE(e.size()>0);
        before_speed.emplace_back(first,first+e.size());
    }
    options.material_print_speed.value = options.material_print_speed.value == slamsFast ? slamsSlow : slamsFast;
    apply();
    CHECK_FALSE(print.finished());
    print.set_task(PrintBase::TaskParams{});
    print.process();print.finalize();
    REQUIRE(print.finished());
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==source_model_stamp);
    CHECK(print.objects().front()->step_state_with_timestamp(slaposSupportTree).timestamp==source_support_stamp);
    CHECK(std::abs(print.print_statistics().estimated_print_time-source_time)>1.e-6);
    REQUIRE(print.print_layers().size()==before_speed.size());
    for(size_t i=0;i<before_speed.size();++i){
        const auto e=print.exposure_layer(i);
        REQUIRE(e.size()==before_speed[i].size());
        CHECK(std::equal(before_speed[i].begin(),before_speed[i].end(),static_cast<const uint8_t*>(e.data())));
    }
    REQUIRE(archive.has_complete_layers(print.print_layers().size()));
    check_archive(200, 160);

    // Changing actual LCD resolution must invalidate and regenerate the raster stack.
    options.display_pixels_x.value = 240;
    apply();
    CHECK_FALSE(print.finished());
    CHECK_THROWS_AS(archive.validate_export(print), Slic3r::SlicingError);
    // Full slicing can replace a queued partial support task before finalize.
    PrintBase::TaskParams partial;
    partial.to_object_step = slaposSupportPoints;
    print.set_task(partial);
    print.set_task(PrintBase::TaskParams{});
    print.process();
    print.finalize();
    REQUIRE(print.finished());
    check_archive(240, 160);

    // A manually cleared support set is intentional, not an auto-generation request.
    object->clear_sla_support_points();
    process(slaposSupportPoints);
    CHECK(print.objects().front()->get_support_points().empty());
    CHECK_FALSE(print.finished());

    // Re-enter automatic mode and verify the support tree and export recover.
    object->sla_points_status = sla::PointsStatus::NoPoints;
    process();
    REQUIRE(print.finished());
    REQUIRE_FALSE(print.objects().front()->get_support_points().empty());
    REQUIRE_FALSE(print.objects().front()->support_mesh().empty());
    check_archive(240, 160);
}


TEST_CASE("Native SLA exposure images update independently for multiple models", "[Model][SLA]")
{
    Model model;
    auto *first = model.add_object();
    first->add_volume(make_cube(20, 20, 10), ModelVolumeType::MODEL_PART, false);
    first->add_instance()->set_offset(Vec3d(15., 20., 0.));
    auto *second = model.add_object();
    second->add_volume(make_cube(10, 10, 8), ModelVolumeType::MODEL_PART, false);
    second->add_instance()->set_offset(Vec3d(60., 20., 0.));

    SLAFullPrintConfig options;
    options.printer_technology.value = ptSLA;
    options.supports_enable.value = false;
    options.pad_enable.value = false;
    options.hollowing_enable.value = false;
    options.layer_height.value = 0.5;
    options.initial_layer_height.value = 0.5;
    options.display_width.value = 100.;
    options.display_height.value = 80.;
    options.display_pixels_x.value = 200;
    options.display_pixels_y.value = 160;
    options.display_orientation.value = sladoLandscape;
    options.display_mirror_x.value = false;
    options.display_mirror_y.value = false;
    options.absolute_correction.value = 0.;
    options.elefant_foot_compensation.value = 0.;

    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    auto slice = [&] {
        print.apply(model, DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams{});
        print.process();
        print.finalize();
        REQUIRE(print.finished());
        REQUIRE(print.objects().size() == 2);
    };
    auto model_area = [&](ObjectID id) {
        const auto *obj = print.get_print_object_by_model_object_id(id);
        REQUIRE(obj != nullptr);
        double area = 0.;
        for (const auto &layer : obj->get_slice_index())
            for (const auto &polygon : layer.get_slice(soModel))
                area += polygon.area();
        return area;
    };
    auto exposure_sum = [&] {
        const auto heights = print.exposure_layer_heights();
        REQUIRE_FALSE(heights.empty());
        uint64_t sum = 0;
        for (size_t i = 0; i < heights.size(); ++i) {
            const auto exposure = print.exposure_layer(i);
            REQUIRE(exposure.size() > 0);
            png::ImageGreyscale image{};
            REQUIRE(png::decode_png(png::ReadBuf{exposure.data(), exposure.size()}, image));
            for (const auto pixel : image.buf) sum += pixel;
        }
        return sum;
    };

    slice();
    const auto layer_heights = print.exposure_layer_heights();
    const auto initial_first = model_area(first->id());
    const auto initial_second = model_area(second->id());
    const auto initial_exposure = exposure_sum();
    REQUIRE(initial_exposure > 0);

    // Edit the first model only. Its hollow interior and drain cylinder must
    // survive through the merged stack, without changing the second model.
    first->config.set_key_value("hollowing_enable", new ConfigOptionBool(true));
    first->config.set_key_value("hollowing_min_thickness", new ConfigOptionFloat(2.));
    first->sla_drain_holes.emplace_back(Vec3f(10.f, 10.f, 0.f), Vec3f(0.f, 0.f, 1.f), 2.f, 8.f);
    slice();
    CHECK(model_area(first->id()) < initial_first);
    CHECK(model_area(second->id()) == Catch::Approx(initial_second));
    CHECK(print.exposure_layer_heights() == layer_heights);
    CHECK(exposure_sum() < initial_exposure);

    first->config.set_key_value("hollowing_enable", new ConfigOptionBool(false));
    first->sla_drain_holes.clear();
    slice();
    CHECK(model_area(first->id()) == Catch::Approx(initial_first));
    CHECK(model_area(second->id()) == Catch::Approx(initial_second));
    CHECK(exposure_sum() == initial_exposure);
}


TEST_CASE("SLA workspace ignores FDM wipe tower placement estimates", "[Model][SLA]")
{
    PresetBundle bundle;
    bundle.printers.select_preset(1);
    auto resin = bundle.full_config();
    REQUIRE(resin.opt_enum<PrinterTechnology>("printer_technology") == ptSLA);
    REQUIRE(resin.option("wipe_tower_x") == nullptr);
    REQUIRE(resin.option("nozzle_diameter") == nullptr);

    // A platform resize formerly requested a two-tool wipe tower estimate even
    // for an empty resin project. The estimate and outline must remain empty.
    const auto type = resolve_wipe_tower_type(resin);
    const auto footprint = estimate_wipe_tower_footprint(resin, type, {0u, 1u}, 0.05, 0.);
    CHECK(footprint.width == 0.);
    CHECK(footprint.depth == 0.);
    CHECK(footprint.height == 0.);
    CHECK(estimate_wipe_tower_first_layer_outline(resin, type, 30., 30., 20.).points.empty());

    // Even stale FDM values may not enable a purge tower under resin technology.
    resin.set_key_value("enable_prime_tower", new ConfigOptionBool(true));
    CHECK_FALSE(prime_tower_is_printed(resin, 2, 1, true));
    CHECK(estimate_wipe_tower_footprint(resin, type, {0u, 1u}, 0.05, 20.).width == 0.);
    // A fresh bundle has no initialized filament slots here. Moving back to
    // FFF must synthesize a valid config without indexing the empty list.
    bundle.printers.select_preset(0);
    const auto fff = bundle.full_config();
    CHECK(fff.opt_enum<PrinterTechnology>("printer_technology") == ptFFF);
    REQUIRE(fff.option<ConfigOptionStrings>("filament_settings_id") != nullptr);
    CHECK(fff.option<ConfigOptionStrings>("filament_settings_id")->values.size() == 1);
}

TEST_CASE("FFF config is valid while filament selections are not initialized", "[Model][SLA]")
{
    PresetBundle bundle;
    bundle.filament_presets.clear();
    const std::vector<std::string> expected = {bundle.filaments.get_selected_preset_name()};
    for (int cycle = 0; cycle < 3; ++cycle) {
        CAPTURE(cycle);
        bundle.printers.select_preset(1);
        const auto resin = bundle.full_config();
        REQUIRE(resin.opt_enum<PrinterTechnology>("printer_technology") == ptSLA);
        CHECK(resin.option("nozzle_diameter") == nullptr);
        CHECK(bundle.filament_presets.empty());

        bundle.printers.select_preset(0);
        for (const bool apply_extruder : {false, true}) {
            CAPTURE(apply_extruder);
            const auto fff = bundle.full_config(apply_extruder);
            REQUIRE(fff.opt_enum<PrinterTechnology>("printer_technology") == ptFFF);
            REQUIRE(fff.option<ConfigOptionStrings>("filament_settings_id") != nullptr);
            CHECK(fff.option<ConfigOptionStrings>("filament_settings_id")->values == expected);
            REQUIRE(fff.option<ConfigOptionInts>("filament_map") != nullptr);
            CHECK(fff.option<ConfigOptionInts>("filament_map")->values.size() == 1);
            CHECK(bundle.filament_presets.empty());
        }
    }

    // A normal configured project must keep its stored selection instead of
    // replacing it with the fallback on either side of a workspace switch.
    bundle.filament_presets = expected;
    bundle.printers.select_preset(1);
    CHECK(bundle.full_config().opt_enum<PrinterTechnology>("printer_technology") == ptSLA);
    CHECK(bundle.filament_presets == expected);
    bundle.printers.select_preset(0);
    const auto restored = bundle.full_config();
    REQUIRE(restored.option<ConfigOptionStrings>("filament_settings_id") != nullptr);
    CHECK(restored.option<ConfigOptionStrings>("filament_settings_id")->values == expected);
    CHECK(bundle.filament_presets == expected);
}


// Included in the Windows native regression gate: use the real processor
// that supplies preview times, with non-extrusion dwell between motion blocks.
TEST_CASE("Native planner exposes layer smoothing line times", "[Model][SLA][LayerTimeSmooth]")
{
    const std::string original =
        "G21\nG90\nM83\nG92 X0 Y0 Z0 E0\nG1 Z0.2 F600\n"
        "; CHANGE_LAYER\n; FEATURE: Inner wall\nG1 X100 Y0 E1 F600\nG1 X0 Y0 E1 F600\n"
        "; CHANGE_LAYER\n; FEATURE: Inner wall\nG1 X100 Y0 E1 F600\nG4 S8\nG1 X0 Y0 E1 F600\n"
        "; CHANGE_LAYER\n; FEATURE: Inner wall\nG1 X100 Y0 E1 F600\nG1 X0 Y0 E1 F600\n"
        "; CHANGE_LAYER\n; FEATURE: Inner wall\nG1 X100 Y0 E1 F600\nG4 S8\nG1 X0 Y0 E1 F600\n"
        "; CHANGE_LAYER\n; FEATURE: Inner wall\nG1 X100 Y0 E1 F600\nG1 X0 Y0 E1 F600\n";
    const auto timings = [](const std::string& code) {
        GCodeProcessor processor;
        processor.initialize_result_moves();
        processor.apply_config(static_cast<const PrintConfig&>(FullPrintConfig::defaults()));
        processor.initialize("layer_smoothing_regression.gcode");
        processor.process_buffer(code);
        const auto lines = static_cast<size_t>(std::count(code.begin(), code.end(), '\n'));
        return processor.layer_smoothing_line_times(lines);
    };
    const auto before = timings(original);
    REQUIRE(before.size() == static_cast<size_t>(std::count(original.begin(), original.end(), '\n')));
    CHECK(std::accumulate(before.begin(), before.end(), 0.0) > 100.0);

    GCodeSmoothing::LayerTimeSmoothConfig config;
    config.min_speed_mm_s = 1.0;
    config.max_slowdown_percent = 60.0;
    config.max_total_time_increase_percent = 50.0;
    config.quality_speed = 1.0;
    config.smooth_radius = 5;
    std::string candidate = original;
    GCodeSmoothing::LayerTimeSmoothReport report;
    REQUIRE(GCodeSmoothing::LayerTimeSmooth::process(candidate, config, &report, &before));
    CHECK(report.time_before_per_layer.size() == 5);
    CHECK(report.native_timing_used);
    const auto after = timings(candidate);
    REQUIRE(after.size() == static_cast<size_t>(std::count(candidate.begin(), candidate.end(), '\n')));
    REQUIRE(GCodeSmoothing::LayerTimeSmooth::verify_native_result(candidate, after, config, report));
    CHECK(report.native_timing_verified);
    CHECK(report.max_jump_after < report.max_jump_before);
    CHECK(candidate.find("; LTS_V5_NATIVE_TIMING=1") != std::string::npos);
}


TEST_CASE("Returning to FFF repairs an empty or malformed purge layout", "[Model][SLA]")
{
    PresetBundle bundle;
    bundle.printers.select_preset(0);
    bundle.filament_presets = {bundle.filaments.get_selected_preset_name(),
                               bundle.filaments.get_selected_preset_name()};
    auto *matrix = bundle.project_config.option<ConfigOptionFloats>("flush_volumes_matrix");
    auto *multiplier = bundle.project_config.option<ConfigOptionFloats>("flush_multiplier");
    auto *pair_volumes = bundle.project_config.option<ConfigOptionFloats>("flush_volumes_vector");
    REQUIRE(matrix);
    REQUIRE(multiplier);
    REQUIRE(pair_volumes);
    for (const bool malformed_matrix : {false, true}) {
        CAPTURE(malformed_matrix);
        matrix->values = malformed_matrix ? std::vector<double>{10., 20., 30.} : std::vector<double>{};
        multiplier->values.clear();
        pair_volumes->values = {123., 456., 789.};
        const auto remembered = matrix->values;
        bundle.printers.select_preset(1);
        bundle.reset_default_nozzle_volume_type();
        bundle.update_multi_material_filament_presets();
        CHECK(matrix->values == remembered);
        CHECK(multiplier->values.empty());
        bundle.printers.select_preset(0);
        bundle.update_multi_material_filament_presets();
        REQUIRE(multiplier->values.size() == size_t(bundle.get_printer_extruder_count()));
        REQUIRE(pair_volumes->values.size() == 4);
        REQUIRE(matrix->values.size() == 4 * multiplier->values.size());
        CHECK(matrix->values[0] == 0.);
        CHECK(matrix->values[1] == 579.);
        CHECK(matrix->values[2] == 579.);
        CHECK(matrix->values[3] == 0.);
        CHECK(bundle.full_config().opt_enum<PrinterTechnology>("printer_technology") == ptFFF);
    }
}

TEST_CASE("SLA drain placement uses inward normal and correct scaled coordinates", "[Model][SLA]")
{
    Transform3d instance = Transform3d::Identity();
    instance.linear() = Eigen::AngleAxisd(0.6, Vec3d::UnitY()).toRotationMatrix() *
                        Vec3d(2., 0.75, 1.4).asDiagonal();
    instance.translation() = Vec3d(20., 15., 3.);
    const Vec3d local_point(5., 6., 7.);
    const Vec3d local_outward = Vec3d(1., 1., 1.).normalized();
    const Vec3d world_point = instance * local_point;
    const Vec3d world_outward = (instance.linear().inverse().transpose() * local_outward).normalized();
    const auto hole = sla::drain_hole_from_surface(instance, world_point, world_outward, 4., 8.);
    REQUIRE(hole.has_value());
    CHECK(hole->pos.cast<double>().isApprox(local_point, 1e-5));
    CHECK(hole->normal.cast<double>().isApprox(-local_outward, 1e-5));
    CHECK(hole->radius == Catch::Approx(2.));
    CHECK(hole->height == Catch::Approx(8.));
    CHECK_FALSE(sla::drain_hole_from_surface(instance, world_point, Vec3d::Zero(), 4., 8.));
    CHECK_FALSE(sla::drain_hole_from_surface(instance, world_point, world_outward, -1., 8.));
    CHECK_FALSE(sla::drain_hole_from_surface(instance, world_point, world_outward, 4., 101.));
    CHECK_FALSE(sla::drain_hole_from_surface(instance, world_point, world_outward,
        std::numeric_limits<double>::quiet_NaN(), 8.));
    Transform3d singular = Transform3d::Identity();
    singular.linear()(0, 0) = 0.;
    CHECK_FALSE(sla::drain_hole_from_surface(singular, world_point, world_outward, 4., 8.));

    Model model;
    auto* object = model.add_object();
    object->add_volume(make_cube(20, 20, 20), ModelVolumeType::MODEL_PART, false);
    auto* inst = object->add_instance();
    inst->set_scaling_factor(Vec3d(2., 0.75, 1.4));
    inst->set_rotation(Vec3d(0., 0.6, 0.));
    object->sla_drain_holes.push_back(*hole);
    SLAFullPrintConfig opts;
    opts.printer_technology.value = ptSLA;
    SLAPrint print;
    print.apply(model, DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(opts)));
    REQUIRE(print.objects().size() == 1);
    const auto* printed = print.objects().front();
    const auto transformed = printed->transformed_drainhole_points();
    REQUIRE(transformed.size() == 1);
    const Vec3d expected_axis = (printed->trafo().linear().inverse().transpose() *
                                hole->normal.cast<double>()).normalized();
    CHECK(transformed[0].normal.cast<double>().isApprox(expected_axis, 1e-5));
    CHECK(transformed[0].normal.norm() == Catch::Approx(1.0));
    CHECK((transformed[0].pos.cast<double>() + expected_axis * sla::HoleStickOutLength)
          .isApprox(printed->trafo() * hole->pos.cast<double>(), 1e-5));
    CHECK(transformed[0].height == Catch::Approx(8. + sla::HoleStickOutLength));
}

TEST_CASE("SLA support quality detects detached, deep and overlapping contacts", "[Model][SLA]")
{
    const TriangleMesh cube = make_cube(20,20,20);
    const sla::IndexedMesh mesh(cube);
    sla::SupportPoints points;
    points.emplace_back(Vec3f(0.f,5.f,5.f), 0.4f, false);
    points.emplace_back(Vec3f(0.f,5.2f,5.f), 0.4f, false);
    points.emplace_back(Vec3f(-2.f,10.f,10.f), 0.4f, false);
    points.emplace_back(Vec3f(2.f,10.f,10.f), 0.4f, false);
    points.emplace_back(Vec3f(0.f,10.f,10.f), -1.f, false);
    const std::vector<Vec3f> samples{Vec3f(10.f,10.f,10.f),Vec3f(-3.f,10.f,10.f),Vec3f(0.1f,5.f,5.f)};
    const auto report = sla::assess_support_quality(mesh, points, samples, 0.5);
    CHECK(report.contacts == 5);
    CHECK(report.invalid_contacts == 1);
    CHECK(report.detached_contacts == 1);
    CHECK(report.deep_contacts == 1);
    CHECK(report.overlapping_pairs == 1);
    CHECK(report.worst_surface_distance_mm == Catch::Approx(2.));
    CHECK(report.sampled_vertices == 3);
    CHECK(report.suspected_penetrating_vertices == 1);
    CHECK(report.suspect_contact_indices.size() == 5);
    CHECK_FALSE(report.overlap_scan_limited);
    // Dense duplicate inputs must be bounded and reported, never quadratic without a limit.
    sla::SupportPoints dense(2100, points.front());
    const auto limited = sla::assess_support_quality(mesh, dense, {}, 0.5);
    CHECK(limited.overlap_scan_limited);
    CHECK(limited.overlapping_pairs == 2000000);
}


TEST_CASE("SLA neutral laser vector hatch clips real contours holes and separate regions", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    auto ring=rect(0,0,10,10);Polygon hole=rect(3,3,4,4).contour;hole.reverse();ring.holes.push_back(hole);
    const ExPolygons section{ring,rect(12,2,2,2)};
    const auto plan=plan_sla_laser_section(section,1.,0.);
    CHECK(plan.area_mm2==Catch::Approx(88.));CHECK(plan.contour_length_mm==Catch::Approx(64.));
    CHECK(plan.hatch_length_mm==Catch::Approx(88.));CHECK(plan.contours.size()==12);
    CHECK(plan.hatches.size()==16);
    for(const auto& seg:plan.hatches) {
        CHECK(std::abs(seg.start.y()-seg.end.y())<1.e-5);
        for(double t:{.2,.5,.8}) {
            const Vec2d p=seg.start+t*(seg.end-seg.start);
            CHECK_FALSE((p.x()>3.&&p.x()<7.&&p.y()>3.&&p.y()<7.));
            CHECK_FALSE((p.x()>10.&&p.x()<12.));
        }
    }
    const auto angled=plan_sla_laser_section(section,.75,45.);
    REQUIRE_FALSE(angled.hatches.empty());CHECK(angled.area_mm2==Catch::Approx(88.));
    for(const auto& seg:angled.hatches) {
        const auto d=seg.end-seg.start;
        CHECK(std::abs(std::abs(d.x())-std::abs(d.y()))<1.e-5);
        for(double t:{.2,.5,.8}) {
            const Vec2d p=seg.start+t*d;const Point point(scaled(p.x()),scaled(p.y()));
            CHECK(std::any_of(section.begin(),section.end(),[&](const auto& poly){return poly.contains(point,true);}));
        }
    }
    const auto csv=plan.csv();
    CHECK(csv.find("Geometry analysis only; not a printer job")!=std::string::npos);
    CHECK(csv.find(",contour,")!=std::string::npos);CHECK(csv.find(",hatch,")!=std::string::npos);
    CHECK(plan_sla_laser_section({},1.,0.).hatches.empty());
    CHECK_THROWS_AS(plan_sla_laser_section(section,.004,0.),SlicingError);
    CHECK_FALSE(plan_sla_laser_section(section,.01,0.).hatches.empty());
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,180.),SlicingError);
    CHECK(sla_laser_vector_angle(135.,true,1)==Catch::Approx(45.));
    CHECK(sla_laser_vector_angle(135.,true,2)==Catch::Approx(135.));
    CHECK(sla_laser_vector_angle(135.,false,1)==Catch::Approx(135.));
    CHECK_THROWS_AS(sla_laser_vector_angle(180.,true,1),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section({rect(0,0,2000,2000)},.005,0.),SlicingError);
}

TEST_CASE("SLA neutral concentric inward rings preserve holes and disappear without crossing gaps", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    auto ring=rect(0,0,10,10);Polygon hole=rect(3,3,4,4).contour;hole.reverse();ring.holes.push_back(hole);
    const ExPolygons section{ring,rect(12,2,2,2)};
    const auto plan=plan_sla_laser_section(section,1.,0.,true);
    CHECK(plan.concentric);CHECK(plan.angle_degrees==0.);
    CHECK(plan.area_mm2==Catch::Approx(88.));CHECK(plan.contour_length_mm==Catch::Approx(64.));
    REQUIRE(plan.hatches.size()==8);CHECK(plan.hatch_length_mm==Catch::Approx(56.));
    for(const auto& seg:plan.hatches)for(double t:{.2,.5,.8}){
        const Vec2d point=seg.start+t*(seg.end-seg.start);
        const Point p(scaled(point.x()),scaled(point.y()));
        CHECK(std::any_of(section.begin(),section.end(),[&](const auto& poly){return poly.contains(p,true);}));
        CHECK_FALSE(point.x()>10.);
    }
    const auto square=plan_sla_laser_section({rect(0,0,10,10)},1.,0.,true);
    CHECK(square.hatches.size()==16);CHECK(square.hatch_length_mm==Catch::Approx(80.));
    const auto fine=plan_sla_laser_section({rect(0,0,1,1)},.005,0.,true);
    CHECK(fine.hatches.size()==396);CHECK(fine.hatch_length_mm==Catch::Approx(198.));
    CHECK(plan_sla_laser_section({rect(0,0,.1,.1)},1.,0.,true).hatches.empty());
    CHECK(plan_sla_laser_section({},1.,0.,true).hatches.empty());
    CHECK_THROWS_AS(plan_sla_laser_section(section,.004,0.,true),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section({rect(0,0,2000,2000)},.005,0.,true),SlicingError);
    CHECK(plan.csv().find(",concentric,")!=std::string::npos);
    CHECK(plan.csv().find(",hatch,")==std::string::npos);
    CHECK(plan.csv().find("angle not applicable")!=std::string::npos);
}

TEST_CASE("SLA neutral contour passes support zero and multiple offsets with last valid fill region", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    const ExPolygons square{rect(0,0,10,10)};
    const auto zero=plan_sla_laser_section(square,1.,0.,false,0,.4);
    CHECK(zero.requested_contour_passes==0);CHECK(zero.applied_contour_passes==0);CHECK(zero.contours.empty());
    CHECK(zero.hatches.size()==10);CHECK(zero.hatch_length_mm==Catch::Approx(100.));
    CHECK(zero.csv().find(",contour,")==std::string::npos);
    CHECK(zero.csv().find("requested/applied: 0/0")!=std::string::npos);
    const auto zero_ring=plan_sla_laser_section(square,1.,0.,true,0,.4);
    CHECK(zero_ring.contours.empty());CHECK(zero_ring.hatches.size()==20);
    CHECK(zero_ring.hatch_length_mm==Catch::Approx(120.));
    REQUIRE_FALSE(zero_ring.hatches.empty());
    CHECK(zero_ring.csv().find(",concentric,")!=std::string::npos);
    const auto multi=plan_sla_laser_section(square,1.,0.,false,3,1.);
    CHECK(multi.area_mm2==Catch::Approx(100.));
    CHECK(multi.requested_contour_passes==3);CHECK(multi.applied_contour_passes==3);
    CHECK(multi.contours.size()==12);CHECK(multi.contour_length_mm==Catch::Approx(96.));
    CHECK(multi.hatches.size()==6);CHECK(multi.hatch_length_mm==Catch::Approx(36.));
    for(const auto& seg:multi.hatches)for(const auto& p:{seg.start,seg.end}){
        CHECK(p.x()>=2.);CHECK(p.x()<=8.);CHECK(p.y()>=2.);CHECK(p.y()<=8.);
    }
    const auto multi_ring=plan_sla_laser_section(square,1.,0.,true,3,1.);
    CHECK(multi_ring.contour_length_mm==Catch::Approx(96.));
    CHECK(multi_ring.hatches.size()==8);CHECK(multi_ring.hatch_length_mm==Catch::Approx(24.));
    const auto exhausted=plan_sla_laser_section({rect(0,0,2,2)},1.,0.,false,5,1.);
    CHECK(exhausted.requested_contour_passes==5);CHECK(exhausted.applied_contour_passes==1);
    CHECK(exhausted.contours.size()==4);CHECK(exhausted.hatch_length_mm==Catch::Approx(4.));
    auto ring=rect(0,0,10,10);Polygon hole=rect(3,3,4,4).contour;hole.reverse();ring.holes.push_back(hole);
    const auto holed=plan_sla_laser_section({ring},.5,0.,false,2,1.);
    CHECK(holed.applied_contour_passes==2);CHECK(holed.contour_length_mm==Catch::Approx(112.));
    for(const auto& seg:holed.hatches)for(double t:{.2,.5,.8}){
        const Vec2d q=seg.start+t*(seg.end-seg.start);
        CHECK_FALSE((q.x()>2.&&q.x()<8.&&q.y()>2.&&q.y()<8.));
    }
    CHECK_THROWS_AS(plan_sla_laser_section(square,1.,0.,false,11,.4),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(square,1.,0.,false,2,.009),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(square,1.,0.,false,2,3.01),SlicingError);
}

TEST_CASE("SLA neutral fine linear and cross-grid fills clip independently with exact directions", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    const auto fine=plan_sla_laser_section({rect(0,0,1,1)},.005,0.);
    CHECK(fine.hatches.size()==200);CHECK(fine.hatch_length_mm==Catch::Approx(200.));
    for(size_t k=0;k<fine.hatches.size();++k){
        CHECK(fine.hatches[k].start.y()==Catch::Approx((double(k)+.5)*.005));
        CHECK(fine.hatches[k].end.y()==Catch::Approx((double(k)+.5)*.005));
    }
    // Full-width moderate work well above the old 20,000 row limit.
    const auto wide=plan_sla_laser_section({rect(0,0,1,101)},.005,0.);
    CHECK(wide.hatches.size()==20200);CHECK(wide.hatch_length_mm==Catch::Approx(20200.));
    const ExPolygons square{rect(0,0,10,10)};
    const auto grid=plan_sla_laser_section(square,1.,0.,false,1,.4,true);
    CHECK(grid.grid);CHECK_FALSE(grid.concentric);CHECK(grid.grid_primary_segments==10);
    REQUIRE(grid.hatches.size()==20);CHECK(grid.hatch_length_mm==Catch::Approx(200.));
    CHECK(grid.contours.size()==4);CHECK(grid.contour_length_mm==Catch::Approx(40.));
    for(size_t i=0;i<grid.hatches.size();++i){
        const auto& q=grid.hatches[i];const auto delta=q.end-q.start;
        if(i<grid.grid_primary_segments)CHECK(std::abs(delta.y())<1.e-5);
        else CHECK(std::abs(delta.x())<1.e-5);
    }
    const auto csv=grid.csv();
    CHECK(csv.find(",0.000000,grid-primary,")!=std::string::npos);
    CHECK(csv.find(",90.000000,grid-cross,")!=std::string::npos);
    auto ring=rect(0,0,10,10);Polygon hole=rect(3,3,4,4).contour;hole.reverse();ring.holes.push_back(hole);
    const ExPolygons regions{ring,rect(12,2,2,2)};
    const auto holed=plan_sla_laser_section(regions,1.,0.,false,1,.4,true);
    CHECK(holed.grid_primary_segments==16);CHECK(holed.hatch_length_mm==Catch::Approx(176.));
    for(const auto& seg:holed.hatches)for(double t:{.2,.5,.8}){
        const Vec2d q=seg.start+t*(seg.end-seg.start);const Point p(scaled(q.x()),scaled(q.y()));
        CHECK(std::any_of(regions.begin(),regions.end(),[&](const auto& poly){return poly.contains(p,true);}));
    }
    const auto angled=plan_sla_laser_section(square,1.,135.,false,0,.4,true);
    CHECK(angled.contours.empty());CHECK(angled.csv().find(",135.000000,grid-primary,")!=std::string::npos);
    CHECK(angled.csv().find(",45.000000,grid-cross,")!=std::string::npos);
    CHECK_THROWS_AS(plan_sla_laser_section(square,.004,0.,false,1,.4,true),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(square,1.,0.,true,1,.4,true),SlicingError);
    // Two individually valid sets must still reject a combined segment excess.
    CHECK_THROWS_AS(plan_sla_laser_section({rect(0,0,550,550)},.005,0.,false,1,.4,true),SlicingError);
}

TEST_CASE("SLA neutral fill density uses the effective geometric pitch in all fill modes", "[Model][SLA]")
{
    const ExPolygon square{Point(scaled(0.),scaled(0.)),Point(scaled(10.),scaled(0.)),
        Point(scaled(10.),scaled(10.)),Point(scaled(0.),scaled(10.))};
    const ExPolygons section{square};
    const auto defaults=plan_sla_laser_section(section,1.,0.);
    const auto full=plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.);
    CHECK(defaults.csv()==full.csv());
    const auto half=plan_sla_laser_section(section,1.,0.,false,1,.4,false,50.);
    CHECK(half.base_spacing_mm==1.);CHECK(half.density_percent==50.);CHECK(half.spacing_mm==2.);
    CHECK(half.hatches.size()==5);CHECK(half.hatch_length_mm==Catch::Approx(50.));
    CHECK(half.contour_length_mm==Catch::Approx(40.));
    CHECK(half.csv().find("effective spacing mm: 2.000000")!=std::string::npos);
    CHECK(half.csv().find(",2.000000,0.000000,hatch,")!=std::string::npos);
    const auto minimum=plan_sla_laser_section(section,.1,0.,false,1,.4,false,5.);
    CHECK(minimum.spacing_mm==Catch::Approx(2.));CHECK(minimum.hatch_length_mm==Catch::Approx(50.));
    const auto rings=plan_sla_laser_section(section,1.,0.,true,1,.4,false,50.);
    CHECK(rings.hatches.size()==8);CHECK(rings.hatch_length_mm==Catch::Approx(32.));
    const auto grid=plan_sla_laser_section(section,1.,0.,false,1,.4,true,50.);
    CHECK(grid.grid_primary_segments==5);CHECK(grid.hatches.size()==10);CHECK(grid.hatch_length_mm==Catch::Approx(100.));
    const auto sparse=plan_sla_laser_section(section,5.,0.,false,1,.4,false,5.);
    CHECK(sparse.spacing_mm==100.);CHECK(sparse.hatches.empty());CHECK(sparse.contours.size()==4);
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,4.99),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.01),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,std::numeric_limits<double>::quiet_NaN()),SlicingError);
}

TEST_CASE("SLA neutral short fill classification measures actual segments without changing geometry", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    auto ring=rect(0,0,10,10);Polygon hole=rect(3,3,4,4).contour;hole.reverse();ring.holes.push_back(hole);
    const ExPolygons section{ring,rect(12,2,2,2)};
    const auto normal=plan_sla_laser_section(section,1.,0.);
    const auto disabled=plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,0.);
    CHECK(disabled.csv()==normal.csv());CHECK(disabled.short_fill_segments==0);
    const auto short_plan=plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,4.);
    CHECK(short_plan.short_fill_segments==10);CHECK(short_plan.short_fill_length_mm==Catch::Approx(28.));
    CHECK(short_plan.hatches.size()==normal.hatches.size());CHECK(short_plan.hatch_length_mm==normal.hatch_length_mm);
    CHECK(short_plan.contour_length_mm==normal.contour_length_mm);
    for(size_t k=0;k<normal.hatches.size();++k){
        CHECK((short_plan.hatches[k].start-normal.hatches[k].start).norm()==0.);
        CHECK((short_plan.hatches[k].end-normal.hatches[k].end).norm()==0.);
    }
    std::istringstream csv(short_plan.csv());std::string line;size_t classified=0;
    while(std::getline(csv,line)){
        if(line.find(",hatch,")!=std::string::npos && line.size()>=2 && line.substr(line.size()-2)==",1")++classified;
        if(line.find(",contour,")!=std::string::npos)CHECK(line.substr(line.size()-2)==",0");
    }
    CHECK(classified==10);
    CHECK(short_plan.csv().find("segment_length_mm,short_fill")!=std::string::npos);
    const auto strict=plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,3.);
    CHECK(strict.short_fill_segments==2);CHECK(strict.short_fill_length_mm==Catch::Approx(4.));
    const auto grid=plan_sla_laser_section(section,1.,0.,false,1,.4,true,100.,4.);
    CHECK(grid.short_fill_segments==20);CHECK(grid.short_fill_length_mm==Catch::Approx(56.));
    const auto rings=plan_sla_laser_section({rect(0,0,10,10)},1.,0.,true,1,.4,false,100.,5.);
    CHECK(rings.short_fill_segments==8);CHECK(rings.short_fill_length_mm==Catch::Approx(24.));
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,-.01),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,100.01),SlicingError);
    CHECK_THROWS_AS(plan_sla_laser_section(section,1.,0.,false,1,.4,false,100.,std::numeric_limits<double>::quiet_NaN()),SlicingError);
}

TEST_CASE("Native SLA islands distinguish positive overlap, holes, touch and unsupported layers", "[Model][SLA]")
{
    auto rect = [](double x, double y, double w, double h) {
        return ExPolygon{Point(scaled(x),scaled(y)), Point(scaled(x+w),scaled(y)),
                         Point(scaled(x+w),scaled(y+h)), Point(scaled(x),scaled(y+h))};
    };
    const ExPolygon supported = rect(0, 0, 10, 10);
    const ExPolygon overlap = rect(9, 2, 2, 2);
    const ExPolygon edge_only = rect(10, 4, 3, 2);
    const ExPolygon separate = rect(20, 20, 2, 2);
    ExPolygons highlighted;
    const auto report = find_sla_layer_islands({overlap, edge_only, separate}, {supported}, 0., &highlighted);
    REQUIRE(highlighted.size() == 2);
    CHECK(highlighted[0] == edge_only);
    CHECK(highlighted[1] == separate);
    REQUIRE(report.size() == 2);
    CHECK(report[0].area_mm2 == Catch::Approx(6.));
    CHECK(report[1].area_mm2 == Catch::Approx(4.));
    CHECK(report[1].center_x_mm == Catch::Approx(21.));
    CHECK(report[1].center_y_mm == Catch::Approx(21.));
    CHECK(find_sla_layer_islands({separate}, {supported}, 4.1).empty());
    // A region inside a hole in the layer below has no material beneath it.
    ExPolygon ring = rect(0,0,10,10);
    Polygon hole = rect(2,2,6,6).contour;
    hole.reverse();
    ring.holes.push_back(hole);
    CHECK(find_sla_layer_islands({rect(3,3,1,1)}, {ring}, 0.).size() == 1);
    // Highlight geometry retains the hole; a bounding-box proxy would fill it.
    CHECK(find_sla_layer_islands({ring}, {}, 0., &highlighted).size() == 1);
    REQUIRE(highlighted.size() == 1);
    CHECK(highlighted.front().holes.size() == 1);
    CHECK(highlighted.front().area() * SCALING_FACTOR * SCALING_FACTOR == Catch::Approx(64.));
    CHECK(find_sla_layer_islands({rect(1,1,2,2)}, {ring}, 0.).empty());
    CHECK(find_sla_layer_islands({separate}, {}, 0.).size() == 1);
    CHECK(find_sla_layer_islands({}, {supported}, 0.).empty());
    CHECK_THROWS_AS(find_sla_layer_islands({separate}, {}, -1.), SlicingError);
}
TEST_CASE("Native SLA layer contact coverage counts connected overhang and disconnected regions exactly", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
                         Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    size_t work=0;
    const auto result=sla_layer_contact_coverage({rect(0,0,10,10),rect(15,0,2,2),rect(21,0,4,4)},
        {rect(0,0,2,10),rect(1,0,2,10),rect(13,0,2,2),rect(21,0,4,4)},.01,work);
    REQUIRE(result.size()==3);
    CHECK(result[0].area_mm2==Catch::Approx(100.));
    CHECK(result[0].covered_mm2==Catch::Approx(30.)); // duplicate 10 mm² only counted once
    CHECK(result[1].covered_mm2==0.); // touching edge has zero contact area
    CHECK(result[2].covered_mm2==Catch::Approx(16.));
    CHECK(result[0].center_x_mm==Catch::Approx(5.));
    ExPolygon ring=rect(0,0,10,10);Polygon hole=rect(2,2,6,6).contour;hole.reverse();ring.holes.push_back(hole);
    const auto coverage=sla_layer_contact_coverage({rect(0,0,10,10)}, {ring},.01,work);
    REQUIRE(coverage.size()==1);CHECK(coverage[0].covered_mm2==Catch::Approx(64.));
    CHECK(sla_layer_contact_coverage({rect(3,3,1,1)},{ring},.01,work)[0].covered_mm2==0.);
    CHECK(sla_layer_contact_coverage({rect(3,3,1,1)},{ring},2.,work).empty());
    size_t limited=0;CHECK_THROWS_AS(sla_layer_contact_coverage({ring},{ring},.01,limited,5),SlicingError);
    CHECK_THROWS_AS(sla_layer_contact_coverage({ring},{ring},-1.,work),SlicingError);
}


TEST_CASE("Native SLA island repair proposes real contacts and preserves manual points", "[Model][SLA]")
{
    Model model;
    auto* object = model.add_object();
    TriangleMesh mesh = make_cube(8, 8, 4);
    TriangleMesh floating = make_cube(6, 6, 3);
    floating.translate(12.f, 0.f, 4.f);
    mesh.merge(floating);
    object->add_volume(mesh, false); // copy model part; keep mesh for surface checks
    object->add_instance()->set_offset(Vec3d(25., 25., 0.));
    const sla::SupportPoint existing(Vec3f(4.f,4.f,0.f), 0.4f, false);
    object->replace_sla_support_points({existing});
    SLAFullPrintConfig options;
    options.printer_technology.value = ptSLA;
    options.supports_enable.value = true;
    options.support_object_elevation.value = 5.;
    options.support_head_front_diameter.value = 0.8;
    options.pad_enable.value = false;
    options.hollowing_enable.value = false;
    options.layer_height.value = 0.25;
    options.initial_layer_height.value = 0.25;
    options.display_width.value = 100.;
    options.display_height.value = 80.;
    options.display_pixels_x.value = 200;
    options.display_pixels_y.value = 160;
    options.display_orientation.value = sladoLandscape;
    options.display_mirror_x.value = false;
    options.display_mirror_y.value = false;
    options.absolute_correction.value = 0.;
    options.elefant_foot_compensation.value = 0.;

    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    auto process = [&] {
        print.apply(model, DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams());
        print.process();
        print.finalize();
        REQUIRE(print.exposure_stack_ready());
    };
    process();
    const auto before = print.island_report();
    REQUIRE(before.disconnected_regions > 0);
    const auto inside=print.support_overlap_report();
    CHECK_FALSE(inside.invalid);CHECK_FALSE(inside.limited);CHECK(inside.checked_layers==print.print_layers().size());
    double independent_volume=0.,independent_peak=0.;size_t positive_layers=0,positive_pairs=0;
    for(const auto& layer:print.print_layers()){
        double layer_area=0.;size_t count=0;
        for(const auto& wrapper:layer.slices()){
            const auto& record=wrapper.get();const auto& model=record.get_slice(soModel);const auto& supports=record.get_slice(soSupport);
            if(model.empty()||supports.empty())continue;
            // Independently measure A minus A\B, not the implementation's
            // direct intersection, on actual native integer sections.
            const auto a=union_ex(model),b=union_ex(supports);
            double model_area=0.,uncovered=0.;
            for(const auto& p:a)model_area+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
            for(const auto& p:diff_ex(a,b))uncovered+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
            const double overlap=std::max(0.,model_area-uncovered);
            if(overlap>1e-10){const size_t n=record.print_obj()->instances().size();count+=n;layer_area+=overlap*double(n);}
        }
        if(count){++positive_layers;positive_pairs+=count;independent_peak=std::max(independent_peak,layer_area);
            independent_volume+=layer_area*layer.slices().front().get().layer_height();}
    }
    CHECK(inside.positive_pairs==positive_pairs);
    CHECK(inside.affected_layers==positive_layers);
    CHECK(inside.overlap_volume_mm3==Catch::Approx(independent_volume).margin(1e-5));
    CHECK(inside.peak_area_mm2==Catch::Approx(independent_peak).margin(1e-5));
    CHECK(inside.instance_layer_pairs>0);
    CHECK(inside.positive_pairs>0);
    CHECK(print.support_overlap_report(0,10).limited);
    const auto support_chain=print.support_chain_report();REQUIRE_FALSE(support_chain.invalid);CHECK_FALSE(support_chain.limited);CHECK(support_chain.checked_layers==print.print_layers().size());CHECK(support_chain.regions>0);
    CHECK(support_chain.unlinked_regions<=support_chain.regions);CHECK(support_chain.unlinked_volume_mm3<=support_chain.volume_mm3+1.e-6);
    double support_volume=0.;for(const auto& layer:print.print_layers())for(const auto& wrapper:layer.slices()){
        const auto& record=wrapper.get();for(const auto& poly:union_ex(record.get_slice(soSupport)))support_volume+=poly.area()*SCALING_FACTOR*SCALING_FACTOR*record.layer_height()*record.print_obj()->instances().size();}
    CHECK(support_chain.volume_mm3==Catch::Approx(support_volume).margin(1.e-5));CHECK(print.support_chain_report(0,10).limited);
    REQUIRE_FALSE(support_chain.reachable_layers.empty());CHECK(support_chain.unlinked_layers.size()==support_chain.affected_layers);
    const auto first_support=support_chain.reachable_layers.front();const auto actual_geometry=print.support_chain_layer_polygons(first_support,true);REQUIRE_FALSE(actual_geometry.empty());
    double geom_area=0.;for(const auto& poly:actual_geometry)geom_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;CHECK(geom_area>0.);
    // Native support slice polygons are in object-local coordinates; the selected physical instance was translated +25/+25 mm.
    const auto& first_record=print.print_layers()[first_support].slices().front().get();const auto& first_local=first_record.get_slice(soSupport);REQUIRE_FALSE(first_local.empty());
    const auto& actual_instance=first_record.print_obj()->instances().front();
    REQUIRE(std::abs(double(actual_instance.rotation))<1.e-6);REQUIRE_FALSE(first_record.print_obj()->is_left_handed());
    auto min_xy=[](const ExPolygons& polys){Point min(std::numeric_limits<coord_t>::max(),std::numeric_limits<coord_t>::max());for(const auto& poly:polys)for(const auto& v:poly.contour.points){min.x()=std::min(min.x(),v.x());min.y()=std::min(min.y(),v.y());}return min;};
    const Point local_min=min_xy(first_local),global_min=min_xy(actual_geometry);
    CHECK(unscaled<double>(global_min.x()-local_min.x()-actual_instance.shift.x())==Catch::Approx(0.).margin(.001));
    CHECK(unscaled<double>(global_min.y()-local_min.y()-actual_instance.shift.y())==Catch::Approx(0.).margin(.001));
    const auto merged_chain=print.merged_chain_report();REQUIRE_FALSE(merged_chain.invalid);CHECK_FALSE(merged_chain.limited);CHECK(merged_chain.checked_layers==print.print_layers().size());
    CHECK(merged_chain.unlinked_regions==merged_chain.locally_isolated_regions+merged_chain.inherited_unlinked_regions);CHECK(merged_chain.locally_isolated_regions>0);CHECK(merged_chain.inherited_unlinked_regions>0);
    CHECK(merged_chain.unlinked_volume_mm3>0.);CHECK(merged_chain.peak_layer>0);CHECK(merged_chain.affected_layer_indices.size()==merged_chain.affected_layers);
    double merged_volume=0.;for(const auto& layer:print.print_layers())for(const auto& region:layer.transformed_slices())merged_volume+=region.area()*SCALING_FACTOR*SCALING_FACTOR*layer.slices().front().get().layer_height();
    CHECK(merged_chain.volume_mm3==Catch::Approx(merged_volume).margin(1.e-5));CHECK(print.merged_chain_report(0,10).limited);
    REQUIRE_FALSE(merged_chain.inherited_layer_indices.empty());const size_t inherited_layer=merged_chain.inherited_layer_indices.front();
    const auto inherited_geo=print.merged_chain_layer_polygons(inherited_layer,true);const auto unlinked_geo=print.merged_chain_layer_polygons(inherited_layer,false);REQUIRE_FALSE(inherited_geo.empty());REQUIRE_FALSE(unlinked_geo.empty());
    double inherited_area=0.,unlinked_area=0.;for(const auto& poly:inherited_geo)inherited_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;for(const auto& poly:unlinked_geo)unlinked_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
    CHECK(inherited_area>0.);CHECK(inherited_area<=unlinked_area+1.e-6);CHECK(diff_ex(inherited_geo,unlinked_geo).empty());
    const auto origin_trace=print.merged_chain_report(10000000,500000,inherited_layer,true);REQUIRE_FALSE(origin_trace.invalid);CHECK_FALSE(origin_trace.limited);REQUIRE_FALSE(origin_trace.origins.empty());
    for(const auto& trace:origin_trace.origins){CHECK(trace.source_layer<=inherited_layer);CHECK(trace.source_area_mm2>0.);CHECK(trace.current_area_mm2>0.);const auto source=print.island_layer_polygons(trace.source_layer-1,0.);
        REQUIRE_FALSE(source.empty());double source_area=0.;for(const auto& poly:source)source_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;CHECK(source_area>=trace.source_area_mm2-1.e-6);}
    const auto coverage=print.layer_contact_report(1.);
    CHECK(coverage.checked_layers==before.checked_layers);
    CHECK(coverage.disconnected_regions==before.disconnected_regions);
    REQUIRE(coverage.weak_regions>0);
    CHECK(coverage.minimum_positive_ratio>0.);
    CHECK(coverage.minimum_positive_ratio<1.);
    REQUIRE(coverage.worst_layer>0);
    CHECK(coverage.worst_layer<=coverage.checked_layers);
    REQUIRE(coverage.affected_layer_indices.size()==coverage.affected_layers);
    CHECK(std::is_sorted(coverage.affected_layer_indices.begin(),coverage.affected_layer_indices.end()));
    REQUIRE(std::find(coverage.affected_layer_indices.begin(),coverage.affected_layer_indices.end(),coverage.worst_layer-1)!=coverage.affected_layer_indices.end());
    REQUIRE(coverage.findings.size()==coverage.weak_regions);
    double expected=0.;
    for(const auto& weak:coverage.findings)if(weak.layer==coverage.worst_layer-1)expected+=weak.region.area_mm2-weak.region.covered_mm2;
    const auto orange=print.weak_contact_layer_polygons(coverage.worst_layer-1,1.);
    REQUIRE_FALSE(orange.empty());double actual=0.;
    for(const auto& polygon:orange)actual+=polygon.area()*SCALING_FACTOR*SCALING_FACTOR;
    CHECK(actual==Catch::Approx(expected).margin(std::max(1e-6,expected*1e-6)));
    const auto islands_on_layer=print.island_layer_polygons(coverage.worst_layer-1);
    if(!islands_on_layer.empty())CHECK(intersection_ex(orange,islands_on_layer).empty());
    CHECK(print.weak_contact_layer_polygons(coverage.checked_layers,1.).empty());
    CHECK_THROWS_AS(print.layer_contact_report(0.),SlicingError);
    SLAIslandSupportPlan weak_plan;std::optional<size_t> weak_layer;
    for(size_t i:coverage.affected_layer_indices){
        auto next=print.island_support_plan(.01,2,1.5,i,1.);
        if(!next.limited&&next.added_points){weak_plan=std::move(next);weak_layer=i;break;}
    }
    REQUIRE(weak_layer);REQUIRE(weak_plan.edits.size()==1);
    CHECK(weak_plan.edits.front().points.front()==existing);
    CHECK(weak_plan.edits.front().points.size()==1+weak_plan.added_points);
    CHECK(object->sla_support_points.size()==1);
    const sla::IndexedMesh weak_surface(mesh);
    for(size_t i=1;i<weak_plan.edits.front().points.size();++i) {
        const auto& p=weak_plan.edits.front().points[i];
        CHECK_FALSE(p.is_new_island);CHECK(weak_surface.squared_distance(p.pos.cast<double>())<1e-8);
        CHECK(p.pos.x()>=0.f);CHECK(p.pos.x()<=8.f);CHECK(std::abs(p.pos.z())<1e-4f);
    }
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,coverage.checked_layers,1.),SlicingError);
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,*weak_layer,0.),SlicingError);
    SLAIslandSupportPlan targeted;std::optional<size_t> source_layer;
    for(size_t layer:before.affected_layer_indices){auto trial=print.island_support_plan(.01,2,1.5,{},.20,layer);if(!trial.limited&&trial.added_points){targeted=std::move(trial);source_layer=layer;break;}}
    REQUIRE(source_layer);REQUIRE(targeted.edits.size()==1);CHECK(targeted.regions==print.island_layer_polygons(*source_layer,.01).size());CHECK(targeted.edits.front().points.front()==existing);
    const sla::IndexedMesh target_surface(mesh);for(size_t i=1;i<targeted.edits.front().points.size();++i){const auto& point=targeted.edits.front().points[i];CHECK(point.is_new_island);CHECK(target_surface.squared_distance(point.pos.cast<double>())<1.e-8);}
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,*weak_layer,1.,source_layer),SlicingError);
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,{},.20,before.checked_layers),SlicingError);
    auto batch_layers=std::vector<size_t>{*source_layer,(*source_layer+1<before.checked_layers)?*source_layer+1:*source_layer-1};std::sort(batch_layers.begin(),batch_layers.end());
    const auto batch=print.island_support_plan(.01,2,1.5,{},.20,{},batch_layers);REQUIRE_FALSE(batch.limited);REQUIRE_FALSE(batch.edits.empty());
    CHECK(batch.regions==print.island_layer_polygons(batch_layers[0],.01).size()+print.island_layer_polygons(batch_layers[1],.01).size());CHECK(batch.edits.front().points.front()==existing);
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,{},.20,{},std::vector<size_t>{*source_layer,*source_layer}),SlicingError);
    CHECK_THROWS_AS(print.island_support_plan(.01,2,1.5,{},.20,*source_layer,batch_layers),SlicingError);
    object->replace_sla_support_points(targeted.edits.front().points);process();CHECK(print.island_report().disconnected_regions<before.disconnected_regions);
    object->replace_sla_support_points({existing});process();CHECK(print.island_report().disconnected_regions==before.disconnected_regions);
    const auto plan = print.island_support_plan();
    CHECK(plan.regions == before.disconnected_regions);
    CHECK(plan.proposed_regions + plan.unresolved_regions == plan.regions);
    REQUIRE(plan.added_points > 0);
    REQUIRE(plan.edits.size() == 1);
    REQUIRE(plan.edits.front().object_id == object->id());
    const auto& contacts = plan.edits.front().points;
    REQUIRE(contacts.size() == 1 + plan.added_points);
    CHECK(contacts.front() == existing);
    CHECK(object->sla_support_points.size() == 1); // proposal is read-only
    const sla::IndexedMesh real_surface(mesh);
    bool found_floating = false;
    for (size_t i = 1; i < contacts.size(); ++i) {
        CHECK(contacts[i].is_new_island);
        CHECK(real_surface.squared_distance(contacts[i].pos.cast<double>()) < 1e-8);
        CHECK(contacts[i].head_front_radius == Catch::Approx(0.4));
        if (contacts[i].pos.x() > 12.f && contacts[i].pos.x() < 18.f &&
            std::abs(contacts[i].pos.z()-4.f) < 1e-4f)
            found_floating = true;
    }
    REQUIRE(found_floating);
    // A broad unsupported island can request multiple spatially separated
    // verified underside contacts without modifying the original plan/input.
    const auto multiple=print.island_support_plan(.01,3,1.5);
    CHECK_FALSE(multiple.limited);
    CHECK(multiple.regions==plan.regions);
    CHECK(multiple.requested_contacts>=multiple.added_points);
    CHECK(multiple.added_points>plan.added_points);
    REQUIRE(multiple.edits.size()==1);
    CHECK(multiple.edits.front().points.front()==existing);
    std::vector<Vec3d> floating_contacts;
    for(size_t i=1;i<multiple.edits.front().points.size();++i) {
        const auto& p=multiple.edits.front().points[i];
        CHECK(p.is_new_island);CHECK(real_surface.squared_distance(p.pos.cast<double>())<1e-8);
        if(p.pos.x()>12.f&&p.pos.x()<18.f&&std::abs(p.pos.z()-4.f)<1e-4f)
            floating_contacts.push_back(p.pos.cast<double>());
    }
    REQUIRE(floating_contacts.size()==3);
    for(size_t i=0;i<floating_contacts.size();++i)for(size_t j=0;j<i;++j)
        CHECK((floating_contacts[i]-floating_contacts[j]).head<2>().norm()>=1.4999);
    CHECK(object->sla_support_points.size()==1);
    CHECK_THROWS_AS(print.island_support_plan(.01,9,1.5),SlicingError);
    CHECK_THROWS_AS(print.island_support_plan(.01,2,.1),SlicingError);
    object->replace_sla_support_points(contacts);
    process();
    REQUIRE_FALSE(print.objects().front()->support_mesh().empty());
    const auto after = print.island_report();
    CHECK(after.disconnected_regions < before.disconnected_regions);
    CHECK(object->sla_support_points.front() == existing);
    CHECK(object->sla_points_status == sla::PointsStatus::UserModified);

    // A model with supports disabled cannot be silently changed by the tool.
    options.supports_enable.value = false;
    process();
    const auto disabled = print.island_support_plan();
    CHECK(disabled.added_points == 0);
    CHECK(disabled.edits.empty());
    CHECK(disabled.unresolved_regions == disabled.regions);
}


TEST_CASE("SLA lasso contour and concave region sampling are bounded and distinct", "[Model][SLA]")
{
    const std::vector<Vec2d> lasso{{0.,0.},{60.,0.},{60.,20.},{20.,20.},{20.,60.},{0.,60.}};
    const auto filled = sla::support_brush_region_samples(lasso,false);
    REQUIRE(filled.positions.size() > 20);
    CHECK_FALSE(filled.coarsened);
    for (const auto& p : filled.positions) {
        CHECK(sla::support_brush_region_contains(lasso,p));
        CHECK_FALSE((p.x() >= 20. && p.y() >= 20.));
    }
    const auto boundary = sla::support_brush_region_samples(lasso,true);
    REQUIRE(boundary.positions.size() > 20);
    CHECK_FALSE(boundary.coarsened);
    for (const auto& p : boundary.positions) {
        bool on_edge = false;
        for (size_t i = 0; i < lasso.size(); ++i) {
            const Vec2d a = lasso[i], b = lasso[(i+1)%lasso.size()];
            const Vec2d ab = b-a;
            const double u = std::clamp((p-a).dot(ab)/ab.squaredNorm(),0.,1.);
            if ((p-(a+u*ab)).squaredNorm() < 1e-8) on_edge = true;
        }
        CHECK(on_edge);
    }
    const std::vector<Vec2d> huge{{0.,0.},{10000.,0.},{10000.,10000.},{0.,10000.}};
    const auto bounded = sla::support_brush_region_samples(huge,false,128);
    REQUIRE_FALSE(bounded.positions.empty());
    CHECK(bounded.positions.size() <= 128);
    CHECK(bounded.coarsened);
    const auto bounded_edges = sla::support_brush_region_samples(huge,true,128);
    CHECK(bounded_edges.positions.size() == 128);
    CHECK(bounded_edges.coarsened);
    CHECK(sla::support_brush_region_samples({{0.,0.},{1.,0.},{0.,1.}},false).positions.empty());
    CHECK(sla::support_brush_region_samples(lasso,false,0).positions.empty());
}


TEST_CASE("SLA visible plane support sampling respects angular and depth tolerances", "[Model][SLA]")
{
    const Vec3d origin(1.,2.,3.), normal(0.,0.,1.);
    CHECK(sla::support_brush_same_plane(origin,normal,Vec3d(20.,30.,3.03),normal));
    CHECK_FALSE(sla::support_brush_same_plane(origin,normal,Vec3d(20.,30.,3.2),normal));
    CHECK_FALSE(sla::support_brush_same_plane(origin,normal,origin,Vec3d(0.2,0.,1.)));
    CHECK_FALSE(sla::support_brush_same_plane(origin,normal,origin,-normal));
    CHECK_FALSE(sla::support_brush_same_plane(origin,Vec3d::Zero(),origin,normal));
    // Simulated visible hit predicate: two coplanar patches separated by an
    // occluded band. Start on the left; four-neighbor flood cannot jump to
    // the disconnected right patch, even though both satisfy the same plane.
    const auto points = sla::support_brush_plane_samples(Vec2d(10.,10.),Vec2d(100.,70.),
        [](const Vec2d& p) { return (p.x() < 30. || p.x() > 60.) && p.y() < 40.; });
    REQUIRE(points.positions.size() > 5);
    for (const auto& p : points.positions) {
        CHECK(p.x() < 30.);
        CHECK(p.y() < 40.);
    }
    const auto rejected = sla::support_brush_plane_samples(Vec2d(50.,20.),Vec2d(100.,70.),
        [](const Vec2d&) { return false; });
    CHECK(rejected.positions.empty());
    size_t raycasts = 0;
    const auto bounded = sla::support_brush_plane_samples(Vec2d(500.,500.),Vec2d(10000.,10000.),
        [&](const Vec2d&) { ++raycasts; return true; }, 128);
    REQUIRE_FALSE(bounded.positions.empty());
    CHECK(bounded.coarsened);
    CHECK(raycasts <= 128);
    CHECK(bounded.positions.size() == raycasts);
}


TEST_CASE("SLA native triangle intersection scan separates contact envelopes and real surface intersections", "[Model][SLA]")
{
    const TriangleMesh cube = make_cube(20,20,20);
    const sla::IndexedMesh model(cube);
    sla::SupportPoints contacts;
    contacts.emplace_back(Vec3f(0.f,5.f,5.f), 0.4f, false);
    indexed_triangle_set support;
    auto add_triangle = [&](const Vec3f& a,const Vec3f& b,const Vec3f& c) {
        const int i = int(support.vertices.size());
        support.vertices.insert(support.vertices.end(),{a,b,c});
        support.indices.emplace_back(i,i+1,i+2);
    };
    // Intended pinhead surface intersection close to its assigned contact.
    add_triangle(Vec3f(-0.2f,5.f,5.f),Vec3f(0.2f,5.f,5.f),Vec3f(0.f,5.2f,5.f));
    // Crosses the model far from the contact; no whole support vertex has
    // to be deeply inside for the actual triangle-surface intersection to count.
    add_triangle(Vec3f(-1.f,10.f,10.f),Vec3f(1.f,10.f,10.f),Vec3f(-1.f,11.f,10.f));
    add_triangle(Vec3f(-2.f,2.f,2.f),Vec3f(-1.f,3.f,2.f),Vec3f(-1.f,2.f,3.f));
    const auto report = sla::assess_support_mesh_intersections(model,contacts,support,0.5);
    CHECK(report.evaluated);
    CHECK_FALSE(report.limited);
    CHECK(report.support_faces == 3);
    CHECK(report.reviewed_faces == 3);
    CHECK(report.invalid_faces == 0);
    CHECK(report.near_tip_pairs > 0);
    CHECK(report.outside_tip_pairs > 0);
    CHECK(report.intersection_pairs == report.near_tip_pairs + report.outside_tip_pairs);
    const auto limited = sla::assess_support_mesh_intersections(model,contacts,support,0.5,1);
    CHECK(limited.limited);
    CHECK(limited.candidate_pairs == 1);
    CHECK(limited.reviewed_faces < 3);

    // Coplanar AABBs overlap, although the triangles are strictly disjoint.
    // The second support triangle intersects the model triangle.
    indexed_triangle_set plane;
    plane.vertices = {Vec3f(0,0,0),Vec3f(2,0,0),Vec3f(0,2,0)};
    plane.indices.emplace_back(0,1,2);
    const sla::IndexedMesh flat(plane);
    indexed_triangle_set planar_support;
    planar_support.vertices = {Vec3f(1.2f,1.2f,0),Vec3f(2,1.2f,0),Vec3f(1.2f,2,0),
        Vec3f(0.5f,0.5f,0),Vec3f(1.f,0.5f,0),Vec3f(0.5f,1.f,0)};
    planar_support.indices.emplace_back(0,1,2);
    planar_support.indices.emplace_back(3,4,5);
    const auto coplanar = sla::assess_support_mesh_intersections(flat,{},planar_support,0.);
    CHECK(coplanar.candidate_pairs == 2);
    CHECK(coplanar.reviewed_faces == 2);
    CHECK(coplanar.intersection_pairs == 1);
    CHECK(coplanar.outside_tip_pairs == 1);
}


TEST_CASE("SLA dual mesh containment detects nested solids without a surface crossing", "[Model][SLA]")
{
    const TriangleMesh large = make_cube(20,20,20);
    auto small = make_cube(4,4,4);
    small.translate(5.f,5.f,5.f);
    const sla::IndexedMesh outer(large), inner(small);

    // The small support is wholly contained by the model and therefore has
    // no triangle pair crossing its outer surface.
    const auto surface = sla::assess_support_mesh_intersections(outer,{},small.its,0.);
    CHECK(surface.intersection_pairs == 0);
    const auto forward = sla::assess_support_containment(outer,{},small.its,0.);
    CHECK(forward.support_in_model.evaluated);
    CHECK_FALSE(forward.support_in_model.limited);
    CHECK(forward.support_in_model.reviewed == small.its.vertices.size());
    CHECK(forward.support_in_model.outside_tip == small.its.vertices.size());
    CHECK(forward.support_in_model.max_suspect_depth_mm == Catch::Approx(9.));
    CHECK(forward.model_in_support.evaluated);
    CHECK(forward.model_in_support.reviewed == large.its.vertices.size());
    CHECK(forward.model_in_support.outside_tip == 0);

    // Swapping meshes finds the inverse containment without inventing
    // surface intersections or treating all distant support tips as safe.
    const auto reverse = sla::assess_support_containment(inner,{},large.its,0.);
    CHECK_FALSE(reverse.reverse_unavailable);
    CHECK(reverse.support_in_model.outside_tip == 0);
    CHECK(reverse.model_in_support.outside_tip == small.its.vertices.size());
    CHECK(reverse.model_in_support.reviewed == small.its.vertices.size());

    auto tip_part = make_cube(0.1,0.1,0.1);
    tip_part.translate(0.1f,5.f,5.f);
    sla::SupportPoints contact;
    contact.emplace_back(Vec3f(0.f,5.f,5.f),0.4f,false);
    const auto tip = sla::assess_support_containment(outer,contact,tip_part.its,0.5);
    CHECK(tip.support_in_model.near_tip == tip_part.its.vertices.size());
    CHECK(tip.support_in_model.outside_tip == 0);
    auto far = make_cube(1,1,1);
    far.translate(40.f,40.f,40.f);
    const auto disjoint = sla::assess_support_containment(outer,{},far.its,0.);
    CHECK(disjoint.support_in_model.reviewed == far.its.vertices.size());
    CHECK(disjoint.support_in_model.geometric_queries == 0);
    CHECK(disjoint.model_in_support.geometric_queries == 0);
    CHECK(disjoint.support_in_model.outside_tip == 0);
    CHECK(disjoint.model_in_support.outside_tip == 0);
    const auto limited = sla::assess_support_containment(outer,{},small.its,0.,1);
    CHECK(limited.support_in_model.limited);
    CHECK(limited.support_in_model.reviewed < small.its.vertices.size());
    CHECK(limited.support_in_model.geometric_queries == 1);
}


TEST_CASE("SLA generated support members retain distinct bodies and joint envelopes", "[Model][SLA]")
{
    using sla::SupportMember;
    using sla::SupportMemberKind;
    const SupportMember pillar{Vec3d(0,0,0),Vec3d(0,0,20),0.5,0.5,SupportMemberKind::Pillar};
    const SupportMember crossing{Vec3d(-10,0,10),Vec3d(10,0,10),0.5,0.5,SupportMemberKind::Bridge};
    const SupportMember endpoint{Vec3d(0,0,20),Vec3d(10,0,20),0.5,0.5,SupportMemberKind::Crossbridge};
    const SupportMember parallel{Vec3d(0.75,0,1),Vec3d(0.75,0,19),0.5,0.5,SupportMemberKind::Pillar};
    const SupportMember far{Vec3d(5,5,0),Vec3d(5,5,20),0.5,0.5,SupportMemberKind::Pillar};
    const SupportMember taper{Vec3d(1.1,0,0),Vec3d(1.1,0,20),1.,0.2,SupportMemberKind::TaperedBridge};
    const auto cross=sla::assess_support_member_clearance({pillar,crossing});
    CHECK(cross.evaluated);
    CHECK(cross.valid_members==2);
    CHECK(cross.pillars==1);
    CHECK(cross.bridges==1);
    CHECK(cross.body_proximity_pairs==1);
    CHECK(cross.end_region_pairs==0);
    const auto joint=sla::assess_support_member_clearance({pillar,endpoint});
    CHECK(joint.crossbridges==1);
    CHECK(joint.body_proximity_pairs==0);
    CHECK(joint.end_region_pairs==1);
    const auto near_parallel=sla::assess_support_member_clearance({pillar,parallel});
    CHECK(near_parallel.body_proximity_pairs==1);
    const auto distant=sla::assess_support_member_clearance({pillar,far});
    CHECK(distant.candidate_pairs==0);
    CHECK(distant.body_proximity_pairs==0);
    const auto tapered=sla::assess_support_member_clearance({pillar,taper});
    CHECK(tapered.tapered_bridges==1);
    CHECK(tapered.body_proximity_pairs==0);
    CHECK(tapered.end_region_pairs==1);
    const auto bounded=sla::assess_support_member_clearance({pillar,crossing,parallel},1);
    CHECK(bounded.limited);
    CHECK(bounded.candidate_pairs==1);
    auto invalid=pillar;
    invalid.end=invalid.start;
    const auto bad=sla::assess_support_member_clearance({pillar,invalid});
    CHECK(bad.invalid_members==1);
    CHECK(bad.valid_members==1);

    // Use the native builder and force its real mesh-merge/metadata cleanup.
    sla::SupportTreeBuilder builder;
    builder.add_pillar(Vec3d(0,0,0),20.,0.5);
    builder.add_bridge(crossing.start,crossing.end,0.5);
    CHECK_FALSE(builder.member_clearance_report().evaluated);
    REQUIRE_FALSE(builder.merge_and_cleanup().indices.empty());
    const auto retained=builder.member_clearance_report();
    CHECK(retained.evaluated);
    CHECK(retained.members==2);
    CHECK(retained.body_proximity_pairs==1);
    CHECK(retained.end_region_pairs==0);
    const sla::SupportTreeBuilder copied(builder);
    CHECK(copied.member_clearance_report().body_proximity_pairs==1);
    const auto& mesh_review=retained.mesh_review;
    CHECK(mesh_review.evaluated);
    CHECK_FALSE(mesh_review.limited);
    CHECK(mesh_review.valid_members==2);
    CHECK(mesh_review.reviewed_pairs==1);
    CHECK(mesh_review.surface_pairs==1);
    CHECK(mesh_review.contained_pairs==0);
    REQUIRE(mesh_review.findings.size()==1);
    CHECK(mesh_review.findings.front().triangle_pairs>0);
    CHECK_FALSE(mesh_review.findings.front().contained);
    CHECK(copied.member_clearance_report().mesh_review.surface_pairs==1);

    // Native 12-sided polygons can be disjoint even though circular-axis
    // screening predicts proximity. Retain the actual facet resolution.
    const Vec3d separation(0.99*std::cos(PI/12.),0.99*std::sin(PI/12.),0.);
    sla::SupportTreeBuilder faceted;
    faceted.add_pillar(Vec3d(0,0,0),20.,.5);
    faceted.add_pillar(separation,20.,.5);
    REQUIRE_FALSE(faceted.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(faceted.merge_and_cleanup().indices.empty());
    const auto facet_report=faceted.member_clearance_report();
    CHECK(facet_report.body_proximity_pairs==1);
    CHECK(facet_report.mesh_review.reviewed_pairs==1);
    CHECK(facet_report.mesh_review.surface_pairs==0);
    CHECK(facet_report.mesh_review.contained_pairs==0);
    CHECK_FALSE(facet_report.mesh_review.limited);

    // A completely contained shorter cylinder has no surface crossing.
    sla::SupportTreeBuilder nested;
    nested.add_pillar(Vec3d(0,0,0),20.,1.);
    nested.add_pillar(Vec3d(0,0,5),10.,.2);
    REQUIRE_FALSE(nested.merge_and_cleanup().indices.empty());
    const auto inner=nested.member_clearance_report().mesh_review;
    CHECK(inner.reviewed_pairs==1);
    CHECK(inner.surface_pairs==0);
    CHECK(inner.contained_pairs==1);
    REQUIRE(inner.findings.size()==1);
    CHECK(inner.findings.front().contained);
    CHECK(inner.containment_queries>0);
    CHECK_FALSE(inner.limited);

    // The original straight-member report remains independent. Include all
    // auxiliary components using the exact same native mesher as the tree.
    sla::SupportTreeBuilder auxiliary;
    const auto pid=auxiliary.add_pillar(Vec3d(0,0,0),20.,.5);
    auxiliary.add_pillar_base(pid,2.,1.5);
    auxiliary.add_junction(Vec3d(0,0,10),.8);
    auxiliary.add_head(0,.5,.2,1.,.1,sla::DOWN,Vec3d(30,0,20));
    auxiliary.add_head(1,.5,.2,1.,.1,sla::DOWN,Vec3d(50,0,20)).invalidate();
    auxiliary.add_anchor(.5,.2,1.,.1,sla::DOWN,Vec3d(40,0,20));
    REQUIRE_FALSE(auxiliary.merged_mesh(24).indices.empty());
    REQUIRE_FALSE(auxiliary.merge_and_cleanup().indices.empty());
    const auto ar=auxiliary.member_clearance_report();
    const auto& ax=ar.auxiliary_mesh_review;
    CHECK(ar.mesh_review.members==1);
    CHECK(ar.mesh_review.reviewed_pairs==0);
    CHECK(ax.straight==1);
    CHECK(ax.heads==1);
    CHECK(ax.junctions==1);
    CHECK(ax.pedestals==1);
    CHECK(ax.anchors==1);
    CHECK(ax.pairs.evaluated);
    CHECK_FALSE(ax.pairs.limited);
    CHECK(ax.pairs.members==5);
    CHECK(ax.pairs.valid_members==5);
    CHECK(ax.mesh_triangles>0);
    CHECK(ax.pairs.reviewed_pairs==2);
    CHECK(ax.pairs.surface_pairs==2);
    auto pair_found=[&](size_t a,size_t b) {
        return std::any_of(ax.pairs.findings.begin(),ax.pairs.findings.end(),[&](const auto& f) {
            return ((f.first==a && f.second==b)||(f.first==b && f.second==a)) &&
                !f.contained && f.triangle_pairs>0;
        });
    };
    CHECK(pair_found(0,2)); // true cylinder/sphere surface crossing
    CHECK(pair_found(0,3)); // actual native base/top and pillar contact
    sla::SupportTreeBuilder auxcopy(auxiliary);
    CHECK(auxcopy.member_clearance_report().auxiliary_mesh_review.pairs.surface_pairs==2);
    sla::SupportTreeBuilder auxmove(std::move(auxcopy));
    CHECK(auxmove.member_clearance_report().auxiliary_mesh_review.heads==1);

    // Native head and model anchor intersect one another at real geometry,
    // even in a tree with no straight members.
    sla::SupportTreeBuilder tips;
    tips.add_head(0,.5,.2,1.,.1,sla::DOWN,Vec3d(0,0,20));
    tips.add_anchor(.5,.2,1.,.1,sla::DOWN,Vec3d(.25,0,20));
    REQUIRE_FALSE(tips.merged_mesh(24).indices.empty());
    REQUIRE_FALSE(tips.merge_and_cleanup().indices.empty());
    const auto tip_pairs=tips.member_clearance_report().auxiliary_mesh_review;
    CHECK(tip_pairs.heads==1);
    CHECK(tip_pairs.anchors==1);
    CHECK(tip_pairs.pairs.reviewed_pairs==1);
    CHECK(tip_pairs.pairs.surface_pairs==1);
    CHECK_FALSE(tip_pairs.pairs.limited);

    // Distinct actual native junction inside a larger closed pillar.
    sla::SupportTreeBuilder auxnested;
    auxnested.add_pillar(Vec3d(0,0,0),20.,3.);
    auxnested.add_junction(Vec3d(0,0,10),.5);
    REQUIRE_FALSE(auxnested.merged_mesh(24).indices.empty());
    REQUIRE_FALSE(auxnested.merge_and_cleanup().indices.empty());
    const auto axn=auxnested.member_clearance_report().auxiliary_mesh_review;
    CHECK_FALSE(axn.pairs.limited);
    CHECK(axn.pairs.reviewed_pairs==1);
    CHECK(axn.pairs.surface_pairs==0);
    CHECK(axn.pairs.containment_queries>0);
    CHECK(axn.pairs.contained_pairs==1);
    REQUIRE(axn.pairs.findings.size()==1);
    CHECK(axn.pairs.findings.front().contained);

    // Previously 513 real sparse junctions exceeded the eager mesh budget.
    // The conservative sweep now completes without remeshing distant spheres.
    sla::SupportTreeBuilder many_aux;
    for(size_t i=0;i<513;++i)
        many_aux.add_junction(Vec3d(double(i)*3.,0,5),.2);
    REQUIRE_FALSE(many_aux.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(many_aux.merge_and_cleanup().indices.empty());
    const auto big=many_aux.member_clearance_report().auxiliary_mesh_review;
    CHECK(big.junctions==513);
    CHECK(big.pairs.evaluated);
    CHECK_FALSE(big.pairs.limited);
    CHECK(big.pairs.valid_members==513);
    CHECK(big.pairs.reviewed_pairs==0);
    CHECK(big.pairs.surface_pairs==0);
    CHECK(big.meshed_components==0);
    CHECK(big.mesh_triangles==0);

    // A genuine pair after the old cutoff still gets the actual native
    // surface evaluation, not a broad-phase-only answer.
    sla::SupportTreeBuilder far_contact;
    far_contact.add_pillar(Vec3d(1536,0,0),10.,.1);
    for(size_t i=0;i<513;++i)
        far_contact.add_junction(Vec3d(double(i)*3.,0,5),.2);
    REQUIRE_FALSE(far_contact.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(far_contact.merge_and_cleanup().indices.empty());
    const auto far_result=far_contact.member_clearance_report().auxiliary_mesh_review;
    CHECK_FALSE(far_result.pairs.limited);
    CHECK(far_result.pairs.valid_members==514);
    CHECK(far_result.pairs.reviewed_pairs==1);
    CHECK(far_result.pairs.surface_pairs==1);
    CHECK(far_result.meshed_components==2);
    REQUIRE(far_result.pairs.findings.size()==1);
    CHECK((far_result.pairs.findings.front().first==513 || far_result.pairs.findings.front().second==513));

    // A dense real case is still explicitly incomplete at a work budget.
    sla::SupportTreeBuilder dense;
    for(size_t i=0;i<50;++i)dense.add_junction(Vec3d(0,0,5),.5);
    REQUIRE_FALSE(dense.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(dense.merge_and_cleanup().indices.empty());
    const auto dense_result=dense.member_clearance_report().auxiliary_mesh_review;
    CHECK(dense_result.pairs.evaluated);
    CHECK(dense_result.pairs.limited);
    CHECK(dense_result.pairs.reviewed_pairs>0);
    CHECK(dense_result.pairs.surface_pairs>0);
    CHECK(dense_result.meshed_components<=50);
}


TEST_CASE("SLA member inspection identifies actual source members and physical wire dimensions", "[Model][SLA]")
{
    using sla::SupportMember;
    using sla::SupportMemberKind;
    const SupportMember pillar{Vec3d(1,2,3),Vec3d(1,2,23),.5,.5,SupportMemberKind::Pillar};
    const SupportMember cross{Vec3d(-9,2,13),Vec3d(11,2,13),.5,.5,SupportMemberKind::Bridge};
    const SupportMember end{Vec3d(1,2,23),Vec3d(11,2,23),.4,.4,SupportMemberKind::Crossbridge};
    const SupportMember taper{Vec3d(30,2,3),Vec3d(33,6,15),1.2,.4,SupportMemberKind::TaperedBridge};
    auto invalid=pillar;invalid.end=invalid.start;
    const auto report=sla::assess_support_member_clearance({invalid,pillar,cross,end,taper});
    REQUIRE(report.inspections.size()==4);
    CHECK(report.invalid_members==1);
    CHECK(report.inspections[0].index==1);
    CHECK(report.inspections[0].member.kind==SupportMemberKind::Pillar);
    CHECK(report.inspections[0].body_pairs==1);
    CHECK(report.inspections[0].end_pairs==1);
    CHECK(report.inspections[1].body_pairs==1);
    CHECK(report.inspections[2].end_pairs==1);
    CHECK(report.inspections[3].index==4);
    CHECK(report.inspections[3].body_pairs==0);
    const auto& member=report.inspections[3].member;
    CHECK((member.start-taper.start).norm()==0.);
    CHECK((member.end-taper.end).norm()==0.);
    CHECK(member.start_radius==taper.start_radius);
    CHECK(member.end_radius==taper.end_radius);
    const auto lines=sla::support_member_outline(member);
    REQUIRE(lines.size()==74);
    CHECK((lines[72]-taper.start).norm()==0.);
    CHECK((lines[73]-taper.end).norm()==0.);
    const Vec3d axis=(taper.end-taper.start).normalized();
    for(size_t i=0;i<72;++i) {
        const auto& p=lines[i];
        const double t=(p-taper.start).dot(axis);
        const bool first=std::abs(t)<1e-8;
        CHECK((first || std::abs(t-(taper.end-taper.start).norm())<1e-8));
        const Vec3d center=first?taper.start:taper.end;
        CHECK_THAT((p-center).norm(),Catch::Matchers::WithinAbs(first?taper.start_radius:taper.end_radius,1e-8));
    }
    CHECK(sla::support_member_outline(invalid).empty());
    std::vector<SupportMember> many;
    for(int i=0;i<501;++i) {
        auto m=pillar;
        m.start.x()+=5.*i; m.end.x()+=5.*i;
        many.push_back(m);
    }
    const auto capped=sla::assess_support_member_clearance(many);
    CHECK(capped.valid_members==501);
    REQUIRE(capped.inspections.size()==500);
    CHECK(capped.inspections.back().index==499);
    CHECK_FALSE(capped.limited);
    // Actual tree metadata after mesh merge, not artificially generated UI samples.
    sla::SupportTreeBuilder builder;
    builder.add_pillar(Vec3d(0,0,0),20.,.5);
    builder.add_bridge(Vec3d(-10,0,10),Vec3d(10,0,10),.5);
    REQUIRE_FALSE(builder.merge_and_cleanup().indices.empty());
    const auto built=builder.member_clearance_report();
    REQUIRE(built.inspections.size()==2);
    CHECK(built.inspections[0].body_pairs==1);
    CHECK(built.inspections[1].body_pairs==1);
    for(const auto& row:built.inspections) CHECK(sla::support_member_outline(row.member).size()==74);
    // Two actual meshed straight members, one vertical and one crossing.
    REQUIRE(built.mesh_steps>=3);
    const auto exact=sla::exact_support_member_overlap(built.inspections[0].member,built.inspections[1].member,built.mesh_steps);
    REQUIRE(exact.valid);CHECK_FALSE(exact.empty);CHECK(exact.overlap_volume_mm3>0.);
    CHECK(exact.overlap_volume_mm3<std::min(exact.first_volume_mm3,exact.second_volume_mm3));
    auto moved_member=built.inspections[1].member;moved_member.start.y()+=10.;moved_member.end.y()+=10.;
    const auto disjoint=sla::exact_support_member_overlap(built.inspections[0].member,moved_member,built.mesh_steps);
    REQUIRE(disjoint.valid);CHECK(disjoint.empty);CHECK(disjoint.overlap_volume_mm3==0.);
    CHECK_FALSE(sla::exact_support_member_overlap(invalid,built.inspections[0].member,built.mesh_steps).valid);
    CHECK(sla::exact_support_member_overlap(built.inspections[0].member,moved_member,0).limited);
}

TEST_CASE("SLA exact auxiliary component overlap uses actual cached bases", "[Model][SLA]")
{
    sla::SupportTreeBuilder builder;
    for(double x:{0.,1.,20.}){
        const long pillar=builder.add_pillar(Vec3d(x,0,0),10.,.5);
        builder.add_pillar_base(pillar,3.,2.);
    }
    REQUIRE_FALSE(builder.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(builder.merge_and_cleanup().indices.empty());
    const auto review=builder.member_clearance_report();
    REQUIRE(review.mesh_steps>=3);REQUIRE(review.auxiliary_mesh_review.straight==3);
    REQUIRE(review.auxiliary_mesh_review.pedestals==3);
    REQUIRE(review.auxiliary_mesh_review.heads==0);REQUIRE(review.auxiliary_mesh_review.junctions==0);
    const size_t bases=review.auxiliary_mesh_review.straight;
    const auto overlap=builder.exact_component_overlap(bases,bases+1);
    INFO("Actual base candidate volumes: " << overlap.first_volume_mm3 << ", " << overlap.second_volume_mm3 << ", intersection " << overlap.overlap_volume_mm3);
    REQUIRE(overlap.valid);CHECK_FALSE(overlap.empty);CHECK(overlap.overlap_volume_mm3>0.);
    CHECK(overlap.overlap_volume_mm3<std::min(overlap.first_volume_mm3,overlap.second_volume_mm3));
    const auto separated=builder.exact_component_overlap(bases,bases+2);
    REQUIRE(separated.valid);CHECK(separated.empty);CHECK(separated.overlap_volume_mm3==0.);
    CHECK_FALSE(builder.exact_component_overlap(bases,bases).valid);
    CHECK_FALSE(builder.exact_component_overlap(bases,100).valid);
    const auto copied=sla::SupportTreeBuilder(builder);
    const auto after_copy=copied.exact_component_overlap(bases,bases+1);
    REQUIRE(after_copy.valid);CHECK(after_copy.overlap_volume_mm3==Catch::Approx(overlap.overlap_volume_mm3));
}

TEST_CASE("SLA uniquely matched pillar diameter override enlarges actual shaft without new straight-member contact", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,4);
    sla::IndexedMesh model(cube.its);
    using sla::SupportMemberKind;
    std::vector<sla::SupportMember> members {
        {Vec3d(4,10,-4),Vec3d(4,10,-12),.5,.5,SupportMemberKind::Pillar},
        {Vec3d(12,10,-4),Vec3d(12,10,-12),.5,.5,SupportMemberKind::Pillar}
    };
    CHECK(sla::clear_pillar_override_radius(model,members,0,150,.5)==Catch::Approx(.75));
    auto blocked=members;
    blocked[1].start.x()=blocked[1].end.x()=5.3;
    CHECK(sla::clear_pillar_override_radius(model,blocked,0,150,.5)==Catch::Approx(.5));
    blocked[1].kind=SupportMemberKind::Bridge;
    CHECK(sla::clear_pillar_override_radius(model,blocked,0,150,.5)==Catch::Approx(.5));
    blocked=members;blocked[0].start.z()=-.4;
    CHECK(sla::clear_pillar_override_radius(model,blocked,0,150,.5)==Catch::Approx(.5));
    const auto key=sla::crossbrace_axis_key(members[0].start,members[0].end);
    REQUIRE(key);
    sla::SupportTreeBuilder original,modified;
    for(auto* b:{&original,&modified}) {
        b->add_pillar(Vec3d(4,10,-12),8.,.5);
        b->add_pillar(Vec3d(12,10,-12),8.,.5);
    }
    const auto initial_volume=std::abs(its_volume(original.merge_and_cleanup()));
    modified.apply_pillar_width_overrides(model,{{*key,150}},.5);
    const auto actual_volume=std::abs(its_volume(modified.merge_and_cleanup()));
    CHECK(actual_volume>initial_volume+.01);
    const auto report=modified.member_clearance_report();
    CHECK(report.pillar_width_overrides_requested==1);CHECK(report.pillar_width_overrides_applied==1);
    REQUIRE(report.inspections.size()==2);
    CHECK(report.inspections[0].member.start_radius==Catch::Approx(.75));
    CHECK(report.inspections[1].member.start_radius==Catch::Approx(.5));
    CHECK(sla::crossbrace_axis_key(report.inspections[0].member.start,report.inspections[0].member.end)==key);
    sla::SupportTreeBuilder copied(modified);CHECK(copied.member_clearance_report().pillar_width_overrides_applied==1);
    sla::SupportTreeBuilder duplicate;
    duplicate.add_pillar(Vec3d(4,10,-12),8.,.5);duplicate.add_pillar(Vec3d(4,10,-12),8.,.5);
    duplicate.apply_pillar_width_overrides(model,{{*key,150}},.5);
    CHECK(duplicate.pillar(0).r==Catch::Approx(.5));CHECK(duplicate.pillar(1).r==Catch::Approx(.5));
    sla::SupportTreeConfig config;
    config.object_elevation_mm=18.;config.head_front_radius_mm=.4;config.head_back_radius_mm=.5;
    config.head_width_mm=2.5;config.head_penetration_mm=.25;config.pillar_connection_mode=sla::PillarConnectionMode::cross;
    config.ground_facing_only=true;config.max_pillar_link_distance_mm=10.;
    sla::SupportPoints contacts{sla::SupportPoint(Vec3f(6,10,0),.4f,false),sla::SupportPoint(Vec3f(12,10,0),.4f,false)};
    auto tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));REQUIRE(tree);
    const auto prior=tree->member_clearance_report();
    std::vector<sla::SupportMember> generated;
    for(const auto& row:prior.inspections)generated.push_back(row.member);
    std::optional<sla::CrossbraceAxisKey> chosen;
    for(size_t i=0;i<generated.size();++i)if(generated[i].kind==SupportMemberKind::Pillar &&
        sla::clear_pillar_override_radius(model,generated,i,125,.5)>generated[i].start_radius+1.e-6){
        chosen=sla::crossbrace_axis_key(generated[i].start,generated[i].end);break;
    }
    REQUIRE(chosen);
    config.crossbrace_width_overrides={{*chosen,125}};
    auto rebuilt=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));REQUIRE(rebuilt);
    const auto after=rebuilt->member_clearance_report();
    CHECK(after.pillar_width_overrides_requested==1);CHECK(after.pillar_width_overrides_applied==1);
    CHECK(after.pillars==prior.pillars);CHECK(after.crossbridges==prior.crossbridges);
    size_t changed=0;
    for(const auto& row:after.inspections)if(row.member.kind==SupportMemberKind::Pillar && row.member.start_radius>.5+1.e-5){
        ++changed;CHECK(sla::crossbrace_axis_key(row.member.start,row.member.end)==chosen);
        CHECK(row.member.start_radius==Catch::Approx(.625));
    }
    CHECK(changed==1);
}

TEST_CASE("SLA generated crossbrace expansion preserves accepted routes and checks actual model envelope", "[Model][SLA]")
{
    auto cube=make_cube(20,20,4);
    sla::IndexedMesh mesh(cube.its);
    // Genuine triangle BVH clearance, surface-envelope rejection and complete
    // containment rejection even when no triangle intersects a segment box.
    CHECK(sla::clear_crossbrace_radius(mesh,Vec3d(4,10,-4),Vec3d(12,10,-8),.5,150,.5)==Catch::Approx(.75));
    CHECK(sla::clear_crossbrace_radius(mesh,Vec3d(4,10,-.8),Vec3d(12,10,-.8),.5,150,.5)==Catch::Approx(.5));
    CHECK(sla::clear_crossbrace_radius(mesh,Vec3d(5,10,2),Vec3d(10,10,2),.2,150,.2)==Catch::Approx(.2));
    CHECK(sla::clear_crossbrace_radius(mesh,Vec3d(4,10,-4),Vec3d(12,10,-8),.5,100,.5)==Catch::Approx(.5));
    CHECK(sla::clear_crossbrace_radius(mesh,Vec3d(4,10,-4),Vec3d(4,10,-4),.5,150,.5)==Catch::Approx(.5));

    sla::SupportPoints contacts{sla::SupportPoint(Vec3f(6,10,0),.4f,false),
        sla::SupportPoint(Vec3f(12,10,0),.4f,false)};
    sla::SupportTreeConfig config;
    config.object_elevation_mm=18.;
    config.head_front_radius_mm=.4;
    config.head_back_radius_mm=.5;
    config.head_width_mm=1.;
    config.head_penetration_mm=.25;
    config.pillar_connection_mode=sla::PillarConnectionMode::cross;
    config.ground_facing_only=true;
    config.max_pillar_link_distance_mm=10.;
    auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));
    REQUIRE(original);
    const auto old=original->member_clearance_report();
    REQUIRE(old.pillars>=2);
    REQUIRE(old.crossbridges>0);
    config.crossbrace_diameter_percent=150;
    auto strong=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));
    REQUIRE(strong);
    const auto report=strong->member_clearance_report();
    CHECK(report.pillars==old.pillars);
    CHECK(report.crossbridges==old.crossbridges);
    size_t enlarged=0;
    for(const auto& row:report.inspections) {
        const auto& member=row.member;
        if(member.kind==sla::SupportMemberKind::Pillar)
            CHECK(member.start_radius==Catch::Approx(.5));
        if(member.kind==sla::SupportMemberKind::Crossbridge && member.start_radius>.5+1.e-6) {
            ++enlarged;
            CHECK(member.start_radius==Catch::Approx(.75));
            CHECK(member.end_radius==Catch::Approx(.75));
            CHECK(sla::clear_crossbrace_radius(mesh,member.start,member.end,.5,150,.5)==Catch::Approx(.75));
        }
    }
    REQUIRE(enlarged>0);
    const auto& original_mesh=original->retrieve_mesh(sla::MeshType::Support);
    const auto& strong_mesh=strong->retrieve_mesh(sla::MeshType::Support);
    REQUIRE_FALSE(original_mesh.indices.empty());
    REQUIRE_FALSE(strong_mesh.indices.empty());
    CHECK(its_volume(strong_mesh)>its_volume(original_mesh)+.01);
    const std::vector<float> levels{-15.f,-13.f,-11.f,-9.f,-7.f,-5.f};
    const auto before=original->slice(levels,0.f),after=strong->slice(levels,0.f);
    REQUIRE(before.size()==levels.size());
    REQUIRE(after.size()==levels.size());
    double before_area=0.,after_area=0.;
    for(size_t i=0;i<levels.size();++i) {
        for(const auto& poly:before[i])before_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
        for(const auto& poly:after[i])after_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
    }
    CHECK(after_area>before_area+.01);

    // Pick the actual axis that the generator has already demonstrated can
    // accept expansion. Return global width to nominal, apply one persisted
    // geometry-keyed override, and verify only that actual crossbrace changes.
    const auto chosen=std::find_if(report.inspections.begin(),report.inspections.end(),[](const auto& row) {
        return row.member.kind==sla::SupportMemberKind::Crossbridge && row.member.start_radius>.5+1.e-6;
    });
    REQUIRE(chosen!=report.inspections.end());
    const auto key=sla::crossbrace_axis_key(chosen->member.start,chosen->member.end);
    REQUIRE(key);
    config.crossbrace_diameter_percent=100;
    REQUIRE(sla::edit_crossbrace_width_override(config.crossbrace_width_overrides,*key,150));
    auto individual=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));
    REQUIRE(individual);
    const auto actual=individual->member_clearance_report();
    CHECK(actual.crossbridges==old.crossbridges);
    size_t individual_wide=0;
    for(const auto& row:actual.inspections)if(row.member.kind==sla::SupportMemberKind::Crossbridge &&
        row.member.start_radius>.5+1.e-6) {
        ++individual_wide;
        CHECK(sla::crossbrace_axis_key(row.member.start,row.member.end)==key);
        CHECK(row.member.start_radius==Catch::Approx(.75));
        CHECK(row.member.end_radius==Catch::Approx(.75));
    }
    CHECK(individual_wide==1);
    CHECK(its_volume(individual->retrieve_mesh(sla::MeshType::Support))>its_volume(original_mesh)+.01);
    REQUIRE(sla::edit_crossbrace_width_override(config.crossbrace_width_overrides,*key,0));
    CHECK(config.crossbrace_width_overrides.empty());

    std::vector<sla::SupportMember> source_members;
    for (const auto& row:old.inspections) source_members.push_back(row.member);
    std::optional<sla::CrossbraceAxisKey> removable;
    for (const auto& m:source_members) if(m.kind==sla::SupportMemberKind::Crossbridge) {
        const auto axis=sla::crossbrace_axis_key(m.start,m.end);
        if (axis && !sla::plan_crossbrace_suppressions(source_members,{*axis}).empty()) {removable=axis;break;}
    }
    REQUIRE(removable);
    REQUIRE(sla::add_crossbrace_suppression(config.crossbrace_suppressions,*removable));
    const auto reduced=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));
    REQUIRE(reduced);
    const auto removed=reduced->member_clearance_report();
    CHECK(removed.crossbrace_suppressions_requested==1);
    REQUIRE(removed.crossbrace_suppressions_applied==1);
    CHECK(removed.crossbridges+1==old.crossbridges);
    CHECK(removed.pillars==old.pillars);
    CHECK(removed.bridges==old.bridges);
    CHECK(removed.tapered_bridges==old.tapered_bridges);
    for (const auto& row:removed.inspections)
        if (row.member.kind==sla::SupportMemberKind::Crossbridge)
            CHECK(sla::crossbrace_axis_key(row.member.start,row.member.end)!=removable);
    CHECK(its_volume(reduced->retrieve_mesh(sla::MeshType::Support))<its_volume(original_mesh)-.01);
    const auto reduced_slices=reduced->slice(levels,0.f);
    REQUIRE(reduced_slices.size()==levels.size());
    double reduced_area=0.;
    for (const auto& layer:reduced_slices) for (const auto& poly:layer) reduced_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
    CHECK(reduced_area<before_area-.01);
    config.crossbrace_suppressions.clear();
    const auto restored=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,config));
    REQUIRE(restored);
    CHECK(restored->member_clearance_report().crossbridges==old.crossbridges);
    CHECK(its_volume(restored->retrieve_mesh(sla::MeshType::Support))==Catch::Approx(its_volume(original_mesh)).margin(.01));
}

TEST_CASE("SLA individual pedestal size reductions preserve real neighboring bases and members", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints contacts{sla::SupportPoint(Vec3f(6,10,0),.35f,false),sla::SupportPoint(Vec3f(12,10,0),.35f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.35;cfg.head_back_radius_mm=.5;cfg.head_width_mm=1.;cfg.head_penetration_mm=.25;
    cfg.base_radius_mm=2.;cfg.base_height_mm=1.5;
    const auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(original);
    const auto before=original->pedestal_size_report();REQUIRE(before.bases.size()>=2);
    const auto first=before.bases.front();REQUIRE(first.nominal_diameter>=2.);REQUIRE(first.nominal_height>=1.);
    REQUIRE(sla::edit_pedestal_size_override(cfg.crossbrace_width_overrides,first.axis,80,70));
    const auto encoded=sla::serialize_crossbrace_width_overrides(cfg.crossbrace_width_overrides);REQUIRE(encoded.rfind("v2 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> decoded;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));REQUIRE(decoded.size()==1);
    CHECK(decoded[0].percent==0);CHECK(decoded[0].base_diameter_percent==80);CHECK(decoded[0].base_height_percent==70);
    CHECK_FALSE(sla::parse_crossbrace_width_overrides(encoded+" trailing",decoded));
    REQUIRE(sla::edit_crossbrace_width_override(decoded,first.axis,125));
    REQUIRE(sla::edit_crossbrace_width_override(decoded,first.axis,0));REQUIRE(decoded.size()==1);CHECK(decoded[0].base_height_percent==70);
    REQUIRE(sla::edit_crossbrace_width_override(decoded,first.axis,125));
    REQUIRE(sla::edit_pedestal_size_override(decoded,first.axis,0,0));REQUIRE(decoded.size()==1);CHECK(decoded[0].percent==125);
    CHECK(sla::serialize_crossbrace_width_overrides(decoded).rfind("v1 ",0)==0);
    CHECK_FALSE(sla::edit_pedestal_size_override(decoded,first.axis,49,70));
    const auto diagonal=sla::crossbrace_axis_key(Vec3d(0,0,0),Vec3d(1,1,1));REQUIRE(diagonal);
    CHECK_FALSE(sla::edit_pedestal_size_override(decoded,*diagonal,80,70));

    const auto reduced=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(reduced);
    const auto after=reduced->pedestal_size_report();CHECK(after.requested==1);REQUIRE(after.applied==1);CHECK(after.bases.size()==before.bases.size());
    for(const auto& b:before.bases){
        const auto found=std::find_if(after.bases.begin(),after.bases.end(),[&](const auto& r){return r.axis==b.axis;});REQUIRE(found!=after.bases.end());
        CHECK(found->base.isApprox(b.base,1e-8));CHECK(found->top_diameter==Catch::Approx(b.top_diameter));
        CHECK(found->pillar_diameter==Catch::Approx(b.pillar_diameter));
        CHECK(found->actual_diameter==Catch::Approx(b.nominal_diameter*(b.axis==first.axis?.8:1.)));
        CHECK(found->actual_height==Catch::Approx(b.nominal_height*(b.axis==first.axis?.7:1.)));
    }
    const auto old_members=original->member_clearance_report(),new_members=reduced->member_clearance_report();
    CHECK(old_members.pillars==new_members.pillars);CHECK(old_members.bridges==new_members.bridges);CHECK(old_members.crossbridges==new_members.crossbridges);
    CHECK(std::abs(its_volume(reduced->retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(original->retrieve_mesh(sla::MeshType::Support)))-.1);
    const auto levels=std::vector<float>{float(first.base.z()+.2)};
    const auto a=original->slice(levels,0.f),b=reduced->slice(levels,0.f);REQUIRE(a.size()==1);REQUIRE(b.size()==1);
    auto area=[](const auto& p){double v=0.;for(const auto& poly:p)v+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;return v;};
    CHECK(area(b.front())<area(a.front())-.1);
    REQUIRE(sla::edit_pedestal_size_override(cfg.crossbrace_width_overrides,first.axis,0,0));
    const auto restored=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(restored);
    CHECK(std::abs(its_volume(restored->retrieve_mesh(sla::MeshType::Support)))==Catch::Approx(std::abs(its_volume(original->retrieve_mesh(sla::MeshType::Support)))).margin(.01));

    // Actual strict object-level project persistence, including legacy
    // geometry metadata, not generic process override import.
    Model project;auto* object=project.add_object();object->add_volume(cube,false);object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_pedestal_size_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const std::string native=(temp.path()/"native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool is_bbl=false,is_orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&is_bbl,&is_orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* native_value=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(native_value);CHECK(native_value->value==encoded);
    const std::string legacy=(temp.path()/"legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));REQUIRE(old.objects.size()==1);
    const auto* old_value=old.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_value);CHECK(old_value->value==encoded);
}
 
TEST_CASE("SLA pedestal enlargement verifies actual model and other support meshes before applying", "[Model][SLA]")
{
    auto source=make_cube(30,30,2);const sla::IndexedMesh model(source.its);
    const Vec3d from(5,5,-10),neighbor(15,5,-10);
    const auto key=sla::crossbrace_axis_key(from,from+Vec3d(0,0,10));REQUIRE(key);
    std::vector<sla::CrossbraceWidthOverride> request;
    REQUIRE(sla::edit_pedestal_size_override(request,*key,125,120));
    CHECK_FALSE(sla::edit_pedestal_size_override(request,*key,151,120));
    const auto encoded=sla::serialize_crossbrace_width_overrides(request);REQUIRE(encoded.rfind("v2 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> parsed;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,parsed));REQUIRE(parsed.size()==1);
    CHECK(parsed[0].base_diameter_percent==125);CHECK(parsed[0].base_height_percent==120);
    CHECK(sla::pedestal_envelope_clear(model,from,2.5,1.8,.2));
    CHECK_FALSE(sla::pedestal_envelope_clear(model,Vec3d(5,5,-.5),2.5,1.8,.2));
    auto embedded=make_cube(20,20,20);embedded.translate(-5.f,-5.f,-15.f);
    CHECK_FALSE(sla::pedestal_envelope_clear(sla::IndexedMesh(embedded.its),from,2.5,1.8,.2));

    auto prepare=[&](sla::SupportTreeBuilder& b,const Vec3d& location){
        const auto a=b.add_pillar(from,10.,.5),other=b.add_pillar(location,10.,.5);
        b.add_pillar_base(a,1.5,2.);b.add_pillar_base(other,1.5,2.);b.ground_level=-10.;
    };
    sla::SupportTreeBuilder baseline,expanded;prepare(baseline,neighbor);prepare(expanded,neighbor);
    baseline.apply_pedestal_size_overrides(model,{}, {},.2);
    expanded.apply_pedestal_size_overrides(model,request,{},.2);
    REQUIRE_FALSE(baseline.merge_and_cleanup().indices.empty());REQUIRE_FALSE(expanded.merge_and_cleanup().indices.empty());
    const auto base_report=baseline.pedestal_size_report(),larger=expanded.pedestal_size_report();
    REQUIRE(base_report.bases.size()==2);REQUIRE(larger.bases.size()==2);REQUIRE(larger.applied==1);CHECK(larger.requested==1);
    for(const auto& b:larger.bases){
        CHECK(b.actual_diameter==Catch::Approx(b.axis==*key?5.:4.));
        CHECK(b.actual_height==Catch::Approx(b.axis==*key?1.8:1.5));
        CHECK(b.top_diameter==Catch::Approx(1.));
    }
    CHECK(std::abs(its_volume(expanded.retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(baseline.retrieve_mesh(sla::MeshType::Support)))+.1);
    sla::SupportTreeBuilder obstructed;prepare(obstructed,Vec3d(9,5,-10));
    obstructed.apply_pedestal_size_overrides(model,request,{},.2);REQUIRE_FALSE(obstructed.merge_and_cleanup().indices.empty());
    const auto blocked=obstructed.pedestal_size_report();CHECK(blocked.requested==1);CHECK(blocked.applied==0);
    for(const auto& b:blocked.bases)CHECK(b.actual_diameter==Catch::Approx(4.));
    sla::SupportTreeBuilder miniature_blocked;prepare(miniature_blocked,neighbor);
    sla::MiniSupportRequest invalid;invalid.upper=Vec3d(5,5,-3.);
    miniature_blocked.apply_pedestal_size_overrides(model,request,{invalid},.2);REQUIRE_FALSE(miniature_blocked.merge_and_cleanup().indices.empty());
    CHECK(miniature_blocked.pedestal_size_report().applied==0);
}

TEST_CASE("SLA independent actual bottom boss preserves base axis and rejects blocked original-profile geometry", "[Model][SLA]")
{
    auto source=make_cube(30,30,2);const sla::IndexedMesh model(source.its);
    const Vec3d from(5,5,-10),neighbor(15,5,-10);
    const auto key=sla::crossbrace_axis_key(from,from+Vec3d(0,0,10));REQUIRE(key);
    std::vector<sla::CrossbraceWidthOverride> request;
    REQUIRE(sla::edit_pedestal_boss_override(request,*key,100,300));
    CHECK_FALSE(sla::edit_pedestal_boss_override(request,*key,1001,300));
    const auto encoded=sla::serialize_crossbrace_width_overrides(request);REQUIRE(encoded.rfind("v6 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> parsed;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,parsed));REQUIRE(parsed.size()==1);
    CHECK(parsed.front().boss_height_cmm==100);CHECK(parsed.front().boss_diameter_cmm==300);
    REQUIRE(sla::edit_crossbrace_width_override(parsed,*key,75));REQUIRE(sla::edit_pedestal_size_override(parsed,*key,100,100,1));
    REQUIRE(sla::edit_pedestal_size_override(parsed,*key,0,0));REQUIRE(sla::edit_crossbrace_width_override(parsed,*key,0));REQUIRE(parsed.size()==1);
    CHECK(parsed.front().boss_height_cmm==100);REQUIRE(sla::edit_pedestal_boss_override(parsed,*key,0,0));CHECK(parsed.empty());
    sla::Pedestal raw(from,1.5,2.,.5);raw.boss_height=1.;raw.boss_radius=1.5;raw.boss_end_radius=.5;
    for(bool square:{false,true}){
        raw.square=square;const auto mesh=sla::get_mesh(raw,45);const size_t n=square?4:45;
        REQUIRE(mesh.vertices.size()==4*n);REQUIRE(mesh.indices.size()==8*n-4);CHECK(std::abs(its_volume(mesh))>10.);
        for(size_t k=0;k<4;++k){
            const double z=from.z()+std::array<double,4>{0.,1.5,1.75,2.5}[k];
            const double r=std::array<double,4>{2.,2.,1.5,.5}[k];
            for(size_t i=0;i<n;++i){const Vec3d d=mesh.vertices[k*n+i].cast<double>()-from;
                CHECK(d.z()+from.z()==Catch::Approx(z).margin(.0001));
                if(square)CHECK(d.head<2>().cwiseAbs().maxCoeff()==Catch::Approx(r).margin(.0001));
                else CHECK(d.head<2>().norm()==Catch::Approx(r).margin(.0001));
            }
        }
    }
    auto prepare=[&](sla::SupportTreeBuilder& b){
        const auto a=b.add_pillar(from,10.,.5),other=b.add_pillar(neighbor,10.,.5);
        b.add_pillar_base(a,1.5,2.);b.add_pillar_base(other,1.5,2.);b.ground_level=-10.;
    };
    sla::SupportTreeBuilder baseline,modified;prepare(baseline);prepare(modified);
    baseline.apply_pedestal_size_overrides(model,{}, {},.2);modified.apply_pedestal_size_overrides(model,request,{},.2);
    REQUIRE_FALSE(baseline.merge_and_cleanup().indices.empty());REQUIRE_FALSE(modified.merge_and_cleanup().indices.empty());
    const auto report=modified.pedestal_size_report();REQUIRE(report.applied==1);REQUIRE(report.bases.size()==2);
    for(const auto& base:report.bases){
        CHECK(base.actual_diameter==Catch::Approx(4.));CHECK(base.actual_height==Catch::Approx(1.5));
        CHECK(base.boss_height==Catch::Approx(base.axis==*key?1.:0.));CHECK(base.boss_diameter==Catch::Approx(base.axis==*key?3.:0.));
    }
    CHECK(std::abs(its_volume(modified.retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(baseline.retrieve_mesh(sla::MeshType::Support)))+.1);
    auto obstacle=make_cube(.1,.1,.1);obstacle.translate(5.9f,5.f,-8.2f);
    auto blocked_mesh=source;blocked_mesh.merge(obstacle);
    sla::SupportTreeBuilder blocked;prepare(blocked);blocked.apply_pedestal_size_overrides(sla::IndexedMesh(blocked_mesh.its),request,{},.02);
    REQUIRE_FALSE(blocked.merge_and_cleanup().indices.empty());CHECK(blocked.pedestal_size_report().applied==0);
    for(const auto& base:blocked.pedestal_size_report().bases)CHECK(base.boss_height==0.);
    Model project;auto* object=project.add_object();object->add_volume(source,false);object->add_instance();
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_boss_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"boss-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(saved);CHECK(saved->value==encoded);
    const auto legacy=(temp.path()/"boss-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_saved);CHECK(old_saved->value==encoded);
}

TEST_CASE("SLA native independent square pedestal preserves its physical side and rejects actual corner obstacles", "[Model][SLA]")
{
    auto source=make_cube(30,30,2);const sla::IndexedMesh model(source.its);
    const Vec3d from(5,5,-10),neighbor(15,5,-10);
    const auto key=sla::crossbrace_axis_key(from,from+Vec3d(0,0,10));REQUIRE(key);
    std::vector<sla::CrossbraceWidthOverride> request;
    REQUIRE(sla::edit_pedestal_size_override(request,*key,100,100,1));
    const auto encoded=sla::serialize_crossbrace_width_overrides(request);REQUIRE(encoded.rfind("v3 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> decoded;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));
    REQUIRE(decoded.size()==1);CHECK(decoded.front().base_shape==1);
    CHECK_FALSE(sla::edit_pedestal_size_override(decoded,*key,100,100,2));
    REQUIRE(sla::edit_crossbrace_width_override(decoded,*key,75));
    REQUIRE(sla::edit_pedestal_size_override(decoded,*key,0,0));REQUIRE(decoded.size()==1);
    CHECK(decoded.front().percent==75);CHECK(decoded.front().base_shape==0);
    CHECK(sla::serialize_crossbrace_width_overrides(decoded).rfind("v2 ",0)==0);
    sla::Pedestal square(from,1.5,2.,.5);square.square=true;
    auto raw=sla::get_mesh(square,45);
    REQUIRE(raw.vertices.size()==8);REQUIRE(raw.indices.size()==12);
    TriangleMesh actual(std::move(raw));
    CHECK(actual.volume()==Catch::Approx(10.5).margin(.001));
    const auto bounds=actual.bounding_box();CHECK(bounds.min.x()==Catch::Approx(3.));CHECK(bounds.max.x()==Catch::Approx(7.));
    CHECK(bounds.min.y()==Catch::Approx(3.));CHECK(bounds.max.y()==Catch::Approx(7.));
    MeshSlicingParamsEx params;params.closing_radius=0.f;
    const auto sections=slice_mesh_ex(actual.its,std::vector<float>{-9.25f},params,[](){});
    REQUIRE(sections.size()==1);REQUIRE(sections.front().size()==1);
    CHECK(sections.front().front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(6.25).margin(.001));
    auto prepare=[&](sla::SupportTreeBuilder& builder){
        const auto a=builder.add_pillar(from,10.,.5),b=builder.add_pillar(neighbor,10.,.5);
        builder.add_pillar_base(a,1.5,2.);builder.add_pillar_base(b,1.5,2.);builder.ground_level=-10.;
    };
    sla::SupportTreeBuilder baseline,shaped;prepare(baseline);prepare(shaped);
    baseline.apply_pedestal_size_overrides(model,{}, {},.2);shaped.apply_pedestal_size_overrides(model,request,{},.2);
    REQUIRE_FALSE(baseline.merge_and_cleanup().indices.empty());REQUIRE_FALSE(shaped.merge_and_cleanup().indices.empty());
    const auto report=shaped.pedestal_size_report();REQUIRE(report.applied==1);
    for(const auto& base:report.bases){
        CHECK(base.actual_square==(base.axis==*key));CHECK(base.actual_diameter==Catch::Approx(4.));
        CHECK(base.actual_height==Catch::Approx(1.5));CHECK(base.top_diameter==Catch::Approx(1.));
    }
    CHECK(std::abs(its_volume(shaped.retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(baseline.retrieve_mesh(sla::MeshType::Support)))+.5);
    // A true model corner outside the old round base lies inside the
    // proposed square prism and must block it, not change the nominal base.
    auto obstacle=make_cube(.15,.15,.15);obstacle.translate(6.7f,6.7f,-9.95f);
    auto obstructed_mesh=source;obstructed_mesh.merge(obstacle);
    sla::SupportTreeBuilder blocked;prepare(blocked);
    blocked.apply_pedestal_size_overrides(sla::IndexedMesh(obstructed_mesh.its),request,{},.02);
    REQUIRE_FALSE(blocked.merge_and_cleanup().indices.empty());CHECK(blocked.pedestal_size_report().applied==0);
    for(const auto& base:blocked.pedestal_size_report().bases)CHECK_FALSE(base.actual_square);
    // Legacy and native project metadata use the same strict v3 parser.
    Model project;auto* object=project.add_object();object->add_volume(source,false);object->add_instance()->set_offset(Vec3d(35,35,0));
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_square_base_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"square-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(saved);CHECK(saved->value==encoded);
    const auto legacy=(temp.path()/"square-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old_model;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old_model,false));
    REQUIRE(old_model.objects.size()==1);const auto* old_saved=old_model.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_saved);CHECK(old_saved->value==encoded);
}

TEST_CASE("SLA actual native square pillar keeps the shaft side and existing joints while rejecting new corner contacts", "[Model][SLA]")
{
    auto source=make_cube(30,30,2);const sla::IndexedMesh model(source.its);
    const Vec3d from(5,5,-10),top(5,5,-2),other(15,5,-10);
    const auto axis=sla::crossbrace_axis_key(from,top);REQUIRE(axis);
    std::vector<sla::CrossbraceWidthOverride> request;
    REQUIRE(sla::edit_pillar_shape_override(request,*axis,1));
    const auto encoded=sla::serialize_crossbrace_width_overrides(request);REQUIRE(encoded.rfind("v4 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> decoded;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));
    REQUIRE(decoded.size()==1);CHECK(decoded.front().pillar_shape==1);
    REQUIRE(sla::edit_crossbrace_width_override(decoded,*axis,75));
    REQUIRE(sla::edit_pillar_shape_override(decoded,*axis,0));REQUIRE(decoded.size()==1);CHECK(decoded.front().percent==75);
    CHECK(sla::serialize_crossbrace_width_overrides(decoded).rfind("v2 ",0)==0);
    sla::Pillar physical(from,8.,.5);physical.square=true;
    const TriangleMesh mesh(sla::get_mesh(physical,45));CHECK(mesh.its.vertices.size()==8);CHECK(mesh.its.indices.size()==12);
    auto solid=mesh;CHECK(solid.volume()==Catch::Approx(8.).margin(.001));
    auto prepare=[&](sla::SupportTreeBuilder& builder){
        const auto a=builder.add_pillar(from,8.,.5),b=builder.add_pillar(other,8.,.5);
        builder.add_pillar_base(a,1.5,2.);builder.add_pillar_base(b,1.5,2.);builder.ground_level=-10.;
    };
    sla::SupportTreeBuilder before,after;prepare(before);prepare(after);
    before.apply_pillar_shape_overrides(model,{},.02);after.apply_pillar_shape_overrides(model,request,.02);
    REQUIRE_FALSE(before.merge_and_cleanup().indices.empty());REQUIRE_FALSE(after.merge_and_cleanup().indices.empty());
    const auto report=after.member_clearance_report();
    CHECK(report.pillar_shape_overrides_requested==1);REQUIRE(report.pillar_shape_overrides_applied==1);
    const auto selected=std::find_if(report.inspections.begin(),report.inspections.end(),[&](const auto& x){return sla::crossbrace_axis_key(x.member.start,x.member.end)==axis;});
    REQUIRE(selected!=report.inspections.end());REQUIRE(selected->member.square);CHECK(selected->member.start_radius==Catch::Approx(.5));
    const auto outline=sla::support_member_outline(selected->member);REQUIRE(outline.size()==74);
    double peak=0.;for(const auto& p:outline)peak=std::max(peak,(p-from).head<2>().cwiseAbs().maxCoeff());
    CHECK(peak==Catch::Approx(.5).margin(.001));
    const sla::SupportMember tiny{Vec3d(5.45,5.45,-3),Vec3d(5.45,5.45,-7),.08,.08,sla::SupportMemberKind::Pillar};
    auto round=selected->member;round.square=false;
    const auto old_overlap=sla::exact_support_member_overlap(round,tiny,45),square_overlap=sla::exact_support_member_overlap(selected->member,tiny,45);
    REQUIRE(old_overlap.valid);REQUIRE(square_overlap.valid);CHECK(old_overlap.overlap_volume_mm3==Catch::Approx(0.).margin(1e-6));CHECK(square_overlap.overlap_volume_mm3>0.);
    CHECK(std::abs(its_volume(after.retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(before.retrieve_mesh(sla::MeshType::Support)))+.2);
    auto corner=make_cube(.08,.08,.2);corner.translate(5.45f,5.45f,-6.f);auto blocked_mesh=source;blocked_mesh.merge(corner);
    sla::SupportTreeBuilder blocked;prepare(blocked);blocked.apply_pillar_shape_overrides(sla::IndexedMesh(blocked_mesh.its),request,.02);
    REQUIRE_FALSE(blocked.merge_and_cleanup().indices.empty());CHECK(blocked.member_clearance_report().pillar_shape_overrides_applied==0);
    for(const auto& row:blocked.member_clearance_report().inspections)CHECK_FALSE(row.member.square);
    Model project;auto* object=project.add_object();object->add_volume(source,false);object->add_instance();
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_square_pillar_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto path=(temp.path()/"pillar-native.3mf").string();StoreParams sp;sp.path=path.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* native=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(native);CHECK(native->value==encoded);
    const auto legacy=(temp.path()/"pillar-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_saved);CHECK(old_saved->value==encoded);
}

TEST_CASE("SLA native independent lower pillar diameter creates a real tapered shaft and preserves existing connections", "[Model][SLA]")
{
    auto source=make_cube(30,30,2);const sla::IndexedMesh model(source.its);
    const Vec3d from(5,5,-10),top(5,5,-2),neighbor(15,5,-10);
    const auto axis=sla::crossbrace_axis_key(from,top);REQUIRE(axis);
    std::vector<sla::CrossbraceWidthOverride> request;
    REQUIRE(sla::edit_pillar_bottom_override(request,*axis,75));
    const auto encoded=sla::serialize_crossbrace_width_overrides(request);REQUIRE(encoded.rfind("v5 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> decoded;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));REQUIRE(decoded.size()==1);
    CHECK(decoded.front().pillar_bottom_percent==75);REQUIRE(sla::edit_pillar_shape_override(decoded,*axis,1));
    REQUIRE(sla::edit_pillar_bottom_override(decoded,*axis,0));REQUIRE(decoded.size()==1);CHECK(decoded.front().pillar_shape==1);
    CHECK(sla::serialize_crossbrace_width_overrides(decoded).rfind("v4 ",0)==0);
    sla::Pillar component(from,8.,.5);component.lower_r=.375;
    TriangleMesh raw(sla::get_mesh(component,45));REQUIRE_FALSE(raw.empty());
    const double factor=45.*std::sin(2.*PI/45.)*.5;
    CHECK(raw.volume()==Catch::Approx(factor*8.*(.375*.375+.375*.5+.5*.5)/3.).margin(.001));
    component.square=true;TriangleMesh square_taper(sla::get_mesh(component,45));
    CHECK(square_taper.volume()==Catch::Approx(4.*8.*(.375*.375+.375*.5+.5*.5)/3.).margin(.001));
    MeshSlicingParamsEx params;params.closing_radius=0.f;
    const auto slices=slice_mesh_ex(raw.its,std::vector<float>{-9.f,-6.f,-3.f},params,[](){});
    REQUIRE(slices.size()==3);REQUIRE(slices[1].size()==1);
    CHECK(slices[1].front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(factor*.4375*.4375).margin(.001));
    auto prepare=[&](sla::SupportTreeBuilder& builder){
        const auto a=builder.add_pillar(from,8.,.5),b=builder.add_pillar(neighbor,8.,.5);
        builder.add_pillar_base(a,1.5,2.);builder.add_pillar_base(b,1.5,2.);builder.ground_level=-10.;
    };
    sla::SupportTreeBuilder baseline,smaller,larger;prepare(baseline);prepare(smaller);prepare(larger);
    baseline.apply_pillar_width_overrides(model,{},.02);smaller.apply_pillar_width_overrides(model,request,.02);
    auto expand=request;REQUIRE(sla::edit_pillar_bottom_override(expand,*axis,150));larger.apply_pillar_width_overrides(model,expand,.02);
    REQUIRE_FALSE(baseline.merge_and_cleanup().indices.empty());REQUIRE_FALSE(smaller.merge_and_cleanup().indices.empty());REQUIRE_FALSE(larger.merge_and_cleanup().indices.empty());
    auto verify=[&](sla::SupportTreeBuilder& builder,double bottom){
        const auto report=builder.member_clearance_report();REQUIRE(report.pillar_bottom_overrides_applied==1);
        const auto row=std::find_if(report.inspections.begin(),report.inspections.end(),[&](const auto& r){return sla::crossbrace_axis_key(r.member.start,r.member.end)==axis;});
        REQUIRE(row!=report.inspections.end());CHECK(row->member.start_radius==Catch::Approx(.5));CHECK(row->member.end_radius==Catch::Approx(bottom));
    };
    verify(smaller,.375);verify(larger,.75);
    CHECK(std::abs(its_volume(smaller.retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(baseline.retrieve_mesh(sla::MeshType::Support))));
    CHECK(std::abs(its_volume(larger.retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(baseline.retrieve_mesh(sla::MeshType::Support))));
    auto obstruction=make_cube(.08,.08,.2);obstruction.translate(5.65f,5.f,-9.7f);
    auto blocked_mesh=source;blocked_mesh.merge(obstruction);
    sla::SupportTreeBuilder blocked;prepare(blocked);blocked.apply_pillar_width_overrides(sla::IndexedMesh(blocked_mesh.its),expand,.02);
    REQUIRE_FALSE(blocked.merge_and_cleanup().indices.empty());CHECK(blocked.member_clearance_report().pillar_bottom_overrides_applied==0);
    for(const auto& row:blocked.member_clearance_report().inspections)CHECK(row.member.start_radius==row.member.end_radius);
    Model project;auto* object=project.add_object();object->add_volume(source,false);object->add_instance();
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_tapered_pillar_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto path=(temp.path()/"taper-native.3mf").string();StoreParams sp;sp.path=path.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* native=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(native);CHECK(native->value==encoded);
    const auto legacy=(temp.path()/"taper-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_saved);CHECK(old_saved->value==encoded);
}

TEST_CASE("SLA independent native needle contact terminal preserves its centerline, penetration and existing routed head", "[Model][SLA]")
{
    auto round=sla::pinhead(.3,.5,1.,45,0),needle=sla::pinhead(.3,.5,1.,45,1);
    REQUIRE(round.vertices.size()==needle.vertices.size());CHECK(round.indices==needle.indices);
    size_t narrowed=0;
    for(size_t i=0;i<round.vertices.size();++i){
        CHECK(round.vertices[i].z()==needle.vertices[i].z());
        CHECK(needle.vertices[i].head<2>().norm()<=round.vertices[i].head<2>().norm()+1.e-6);
        if((needle.vertices[i]-round.vertices[i]).norm()>1.e-5)++narrowed;
    }
    REQUIRE(narrowed>0);CHECK(std::abs(its_volume(needle))<std::abs(its_volume(round)));
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(12,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(original);
    const auto before=original->head_width_report();REQUIRE(before.heads.size()==2);const auto chosen=before.heads.front();
    REQUIRE(sla::edit_head_shape_request(cfg.manual_head_widths,chosen.contact,1));
    const auto encoded=sla::serialize_head_width_requests(cfg.manual_head_widths);REQUIRE(encoded.rfind("v2 ",0)==0);
    std::vector<sla::HeadWidthRequest> decoded;REQUIRE(sla::parse_head_width_requests(encoded,decoded));REQUIRE(decoded.size()==1);
    CHECK(decoded.front().tip_shape==1);CHECK(decoded.front().width==-1.);
    REQUIRE(sla::edit_head_width_request(decoded,chosen.contact,1.3));
    REQUIRE(sla::edit_head_width_request(decoded,chosen.contact,std::nullopt));REQUIRE(decoded.size()==1);CHECK(decoded.front().tip_shape==1);
    REQUIRE(sla::edit_head_shape_request(decoded,chosen.contact,0));CHECK(decoded.empty());
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto after=modified->head_width_report();REQUIRE(after.applied==1);CHECK_FALSE(after.blocked);REQUIRE(after.heads.size()==before.heads.size());
    for(const auto& old:before.heads){
        const auto found=std::find_if(after.heads.begin(),after.heads.end(),[&](const auto& h){return h.id==old.id;});REQUIRE(found!=after.heads.end());
        CHECK(found->contact.isApprox(old.contact,1e-7));CHECK(found->direction.isApprox(old.direction,1e-7));CHECK(found->width==Catch::Approx(old.width));
        CHECK(found->penetration==Catch::Approx(old.penetration));CHECK(found->exposed_length==Catch::Approx(old.exposed_length));
        CHECK(found->tip_shape==(old.id==chosen.id?1:0));
    }
    CHECK(std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(original->retrieve_mesh(sla::MeshType::Support))));
    Model project;auto* object=project.add_object();object->add_volume(cube,false);
    auto* instance=object->add_instance();instance->set_offset(Vec3d(35,25,0));object->sla_support_points=pts;object->sla_points_status=sla::PointsStatus::UserModified;
    object->config.set_key_value("support_manual_head_widths",new ConfigOptionString(encoded));
    const Vec3d world=instance->get_matrix()*chosen.contact;
    ScopedSlic3rTemporaryDir temp("entropy_needle_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto path=(temp.path()/"needle-native.3mf").string();StoreParams sp;sp.path=path.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    auto check_reopened=[&](Model& model){
        REQUIRE(model.objects.size()==1);const auto* restored=model.objects.front();REQUIRE(restored->instances.size()==1);
        const auto* value=restored->config.get().option<ConfigOptionString>("support_manual_head_widths");REQUIRE(value);
        std::vector<sla::HeadWidthRequest> requests;REQUIRE(sla::parse_head_width_requests(value->value,requests));REQUIRE(requests.size()==1);
        CHECK(requests.front().tip_shape==1);CHECK(requests.front().width==-1.);
        REQUIRE((restored->instances.front()->get_matrix()*requests.front().contact-world).norm()<.001);
    };
    check_reopened(reopened);
    const auto legacy=(temp.path()/"needle-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));check_reopened(old);
}

TEST_CASE("SLA default native head shapes regenerate actual automatic contacts and preserve independent manual settings", "[Model][SLA]")
{
    const auto cube=make_cube(40,20,10);const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(30,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=5.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    cfg.head_widths_manual_contacts=false;
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto before=baseline->head_width_report();REQUIRE(before.heads.size()==2);
    const auto members=baseline->member_clearance_report();REQUIRE(members.members==2);
    for(int shape=1;shape<=4;++shape){
        cfg.native_head_shape=shape;
        const auto changed=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(changed);
        const auto report=changed->head_width_report();REQUIRE(report.default_shape_requested==2);REQUIRE(report.default_shape_applied==2);
        CHECK_FALSE(report.default_shape_blocked);CHECK_FALSE(report.default_shape_limited);CHECK(report.default_shape_excluded==0);CHECK(report.requested==0);
        REQUIRE(report.heads.size()==before.heads.size());
        for(const auto& old:before.heads){const auto found=std::find_if(report.heads.begin(),report.heads.end(),[&](const auto& h){return h.id==old.id;});REQUIRE(found!=report.heads.end());
            CHECK(found->tip_shape==shape);CHECK(found->contact.isApprox(old.contact,1.e-7));CHECK(found->direction.isApprox(old.direction,1.e-7));CHECK(found->penetration==Catch::Approx(old.penetration));CHECK(found->width==Catch::Approx(old.width));}
        CHECK(std::abs(its_volume(changed->retrieve_mesh(sla::MeshType::Support))-its_volume(baseline->retrieve_mesh(sla::MeshType::Support)))>1.e-5);
    }
    cfg.head_widths_manual_contacts=true;cfg.native_head_shape=1;const auto selected=before.heads.front();
    REQUIRE(sla::edit_head_width_request(cfg.manual_head_widths,selected.contact,selected.width));
    const auto mixed=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(mixed);
    const auto mix=mixed->head_width_report();REQUIRE(mix.default_shape_applied==1);CHECK(mix.default_shape_excluded==1);CHECK(mix.applied==1);CHECK_FALSE(mix.default_shape_blocked);
    for(const auto& h:mix.heads)CHECK(h.tip_shape==(h.id==selected.id?0:1));
    cfg.manual_head_widths.clear();
    const auto key=sla::crossbrace_axis_key(members.inspections.front().member.start,members.inspections.front().member.end);REQUIRE(key);
    REQUIRE(sla::edit_crossbrace_width_override(cfg.crossbrace_width_overrides,*key,100));
    const auto protected_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(protected_tree);
    const auto protected_report=protected_tree->head_width_report();CHECK(protected_report.default_shape_blocked);CHECK(protected_report.default_shape_applied==0);
    for(const auto& h:protected_report.heads)CHECK(h.tip_shape==0);
    Model project;auto* object=project.add_object();object->add_volume(cube,false);object->add_instance();
    object->config.set_key_value("support_native_head_shape",new ConfigOptionInt(4));
    ScopedSlic3rTemporaryDir temp("entropy_default_head_shape_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"native-shape.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionInt>("support_native_head_shape");REQUIRE(saved);CHECK(saved->value==4);
    const auto legacy=(temp.path()/"legacy-shape.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionInt>("support_native_head_shape");REQUIRE(old_saved);CHECK(old_saved->value==4);
}

TEST_CASE("SLA object default native pillar style regenerates actual supports and respects individual exceptions without per-axis storage", "[Model][SLA]")
{
    const auto cube=make_cube(80,20,10);const sla::SupportPoints pts{sla::SupportPoint(Vec3f(15,10,0),.3f,false),sla::SupportPoint(Vec3f(65,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=5.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto base=baseline->member_clearance_report();REQUIRE(base.members==2);REQUIRE(base.pillars==2);
    const auto axis=sla::crossbrace_axis_key(base.inspections.front().member.start,base.inspections.front().member.end);REQUIRE(axis);
    const double nominal=base.inspections.front().member.start_radius;
    cfg.native_pillar_style=2;
    REQUIRE(sla::edit_crossbrace_width_override(cfg.crossbrace_width_overrides,*axis,75));
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto report=modified->member_clearance_report();REQUIRE(report.default_styles_requested==1);REQUIRE(report.default_styles_applied==1);CHECK(report.default_styles_excluded==1);CHECK(report.pillar_width_overrides_applied==1);
    for(const auto& r:report.inspections){
        REQUIRE(r.member.kind==sla::SupportMemberKind::Pillar);
        if(sla::crossbrace_axis_key(r.member.start,r.member.end)==axis){
            CHECK(r.member.start_radius==Catch::Approx(nominal*.75));CHECK(r.member.end_radius==Catch::Approx(nominal*.75));
        }else{
            CHECK(r.member.start_radius==Catch::Approx(std::min(r.member.end_radius,std::max(r.member.direct_tip_radius,.65*r.member.end_radius))));
            CHECK(r.member.start_radius<r.member.end_radius);
        }
    }
    cfg.crossbrace_width_overrides.clear();cfg.native_pillar_style=3;
    const auto regenerated=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(regenerated);
    const auto fine=regenerated->member_clearance_report();CHECK(fine.default_styles_requested==2);CHECK(fine.default_styles_applied==2);CHECK(fine.default_styles_excluded==0);
    for(const auto& r:fine.inspections){CHECK(r.member.start_radius==Catch::Approx(r.member.direct_tip_radius));CHECK(r.member.end_radius==Catch::Approx(r.member.direct_tip_radius));}
    // More than 64 actual directly attached head/pillar components need
    // no persistent per-axis record. Standard geometry has no change and
    // is not a claim that unlimited reductions are safe.
    sla::SupportTreeBuilder many;
    for(size_t i=0;i<65;++i){
        const Vec3d position(double(i%13)*2.,double(i/13)*2.,0.);
        many.add_head(unsigned(i),.5,.3,1.,.25,sla::DOWN,position);
        many.add_pillar(long(i),3.);
    }
    many.ground_level=-5.;many.apply_pillar_width_overrides(sla::IndexedMesh(cube.its),{},.02,1);
    REQUIRE_FALSE(many.merge_and_cleanup().indices.empty());
    const auto many_report=many.member_clearance_report();CHECK(many_report.default_styles_requested==65);CHECK(many_report.default_styles_applied==65);CHECK(many_report.default_styles_excluded==0);
    const sla::SupportTreeBuilder copied(many);CHECK(copied.member_clearance_report().default_styles_applied==65);
    Model project;auto* object=project.add_object();object->add_volume(cube,false);object->add_instance();
    object->config.set_key_value("support_native_pillar_style",new ConfigOptionInt(3));
    ScopedSlic3rTemporaryDir temp("entropy_default_style_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"default-style-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionInt>("support_native_pillar_style");REQUIRE(saved);CHECK(saved->value==3);
    const auto legacy=(temp.path()/"default-style-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionInt>("support_native_pillar_style");REQUIRE(old_saved);CHECK(old_saved->value==3);
}

TEST_CASE("SLA native direct-head batch style preserves independent dimensions and verifies actual multi-pillar rebuild", "[Model][SLA]")
{
    const auto cube=make_cube(80,20,10);const sla::SupportPoints pts{sla::SupportPoint(Vec3f(15,10,0),.3f,false),sla::SupportPoint(Vec3f(65,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto before=baseline->member_clearance_report();std::vector<sla::SupportMember> members;
    for(const auto& row:before.inspections)members.push_back(row.member);
    const auto plan=sla::plan_pillar_style_batch(members,{},2);REQUIRE(plan.valid);REQUIRE(plan.eligible==2);REQUIRE(plan.changed==2);REQUIRE(plan.requests.size()==2);
    for(const auto& req:plan.requests)CHECK(req.pillar_style==2);
    const auto first=plan.requests.front().axis;
    std::vector<sla::CrossbraceWidthOverride> custom;
    REQUIRE(sla::edit_crossbrace_width_override(custom,first,75));REQUIRE(sla::edit_pedestal_boss_override(custom,first,50,200));
    const auto preserve=sla::plan_pillar_style_batch(members,custom,3);REQUIRE(preserve.valid);CHECK(preserve.preserved_custom==1);CHECK(preserve.changed==1);REQUIRE(preserve.requests.size()==2);
    const auto found=std::find_if(preserve.requests.begin(),preserve.requests.end(),[&](const auto& r){return r.axis==first;});REQUIRE(found!=preserve.requests.end());
    CHECK(found->percent==75);CHECK(found->boss_height_cmm==50);CHECK(found->boss_diameter_cmm==200);CHECK(found->pillar_style==0);
    const auto reset=sla::plan_pillar_style_batch(members,plan.requests,0);REQUIRE(reset.valid);CHECK(reset.changed==2);CHECK(reset.requests.empty());
    cfg.crossbrace_width_overrides=plan.requests;
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto after=modified->member_clearance_report();REQUIRE(after.pillar_styles_requested==2);REQUIRE(after.pillar_styles_applied==2);
    size_t actual=0;
    for(const auto& row:after.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar&&row.member.direct_tip_radius>0.){
        CHECK(row.member.start_radius==Catch::Approx(std::min(row.member.end_radius,std::max(row.member.direct_tip_radius,.65*row.member.end_radius))));
        CHECK(row.member.start_radius<row.member.end_radius);++actual;
    }
    CHECK(actual==2);CHECK(std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(baseline->retrieve_mesh(sla::MeshType::Support))));
    // A repeated real physical axis is deliberately ambiguous.
    auto duplicate=members;const auto direct=std::find_if(members.begin(),members.end(),[](const auto& m){return m.kind==sla::SupportMemberKind::Pillar&&m.direct_tip_radius>0.;});REQUIRE(direct!=members.end());duplicate.push_back(*direct);
    const auto ambiguous=sla::plan_pillar_style_batch(duplicate,{},3);REQUIRE(ambiguous.valid);CHECK(ambiguous.ambiguous>=2);CHECK(ambiguous.changed==1);
    // The existing bound is atomic, never silently select only the first 64.
    std::vector<sla::SupportMember> large;
    for(int i=0;i<65;++i)large.push_back({Vec3d(i*2.,0,10),Vec3d(i*2.,0,0),.5,.5,sla::SupportMemberKind::Pillar,false,.3});
    const auto limited=sla::plan_pillar_style_batch(large,{},2);CHECK_FALSE(limited.valid);CHECK(limited.limited);CHECK(limited.eligible==65);CHECK(limited.requests.empty());CHECK(limited.changed==0);
}

TEST_CASE("SLA original native shaft styles use the actual contact radius and preserve original pillar connections", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto head=baseline->head_width_report();REQUIRE(head.heads.size()==1);
    const auto before=baseline->member_clearance_report();const auto needle=std::find_if(before.inspections.begin(),before.inspections.end(),[](const auto& r){return r.member.kind==sla::SupportMemberKind::Pillar;});
    REQUIRE(needle!=before.inspections.end());const auto key=sla::crossbrace_axis_key(needle->member.start,needle->member.end);REQUIRE(key);
    const double nominal=needle->member.start_radius,tip=head.heads.front().front_diameter/2.;
    REQUIRE(nominal>tip);
    std::string encoded;
    for(int style=1;style<=3;++style){
        cfg.crossbrace_width_overrides.clear();REQUIRE(sla::edit_pillar_style_override(cfg.crossbrace_width_overrides,*key,style));
        encoded=sla::serialize_crossbrace_width_overrides(cfg.crossbrace_width_overrides);REQUIRE(encoded.rfind("v7 ",0)==0);
        std::vector<sla::CrossbraceWidthOverride> decoded;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));REQUIRE(decoded.size()==1);CHECK(decoded.front().pillar_style==style);
        REQUIRE(sla::edit_pedestal_boss_override(decoded,*key,50,200));REQUIRE(sla::edit_pedestal_boss_override(decoded,*key,0,0));REQUIRE(decoded.size()==1);CHECK(decoded.front().pillar_style==style);
        REQUIRE(sla::edit_pillar_style_override(decoded,*key,0));CHECK(decoded.empty());
        const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
        const auto report=modified->member_clearance_report();REQUIRE(report.pillar_styles_requested==1);REQUIRE(report.pillar_styles_applied==1);
        const auto found=std::find_if(report.inspections.begin(),report.inspections.end(),[&](const auto& r){return r.member.kind==sla::SupportMemberKind::Pillar&&sla::crossbrace_axis_key(r.member.start,r.member.end)==key;});REQUIRE(found!=report.inspections.end());
        const double top=style==1?nominal:style==2?std::min(nominal,std::max(tip,.65*nominal)):std::min(nominal,tip);
        const double bottom=style==3?tip:nominal;
        CHECK(found->member.start_radius==Catch::Approx(top));CHECK(found->member.end_radius==Catch::Approx(bottom));
        const auto after=modified->head_width_report();REQUIRE(after.heads.size()==1);CHECK(after.heads.front().contact.isApprox(head.heads.front().contact,1.e-7));CHECK(after.heads.front().width==Catch::Approx(head.heads.front().width));
        const double v=std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support))),v0=std::abs(its_volume(baseline->retrieve_mesh(sla::MeshType::Support)));
        if(style==1)CHECK(v==Catch::Approx(v0).margin(.0001));else CHECK(v<v0);
    }
    sla::SupportTreeBuilder unrelated;const Vec3d base(3,3,-10);unrelated.add_pillar(base,8.,.5);unrelated.ground_level=-10.;
    const auto unrelated_key=sla::crossbrace_axis_key(base,base+Vec3d(0,0,8));REQUIRE(unrelated_key);
    std::vector<sla::CrossbraceWidthOverride> no_head;REQUIRE(sla::edit_pillar_style_override(no_head,*unrelated_key,3));
    unrelated.apply_pillar_width_overrides(sla::IndexedMesh(cube.its),no_head,.02);REQUIRE_FALSE(unrelated.merge_and_cleanup().indices.empty());
    CHECK(unrelated.member_clearance_report().pillar_styles_requested==1);CHECK(unrelated.member_clearance_report().pillar_styles_applied==0);
    Model project;auto* object=project.add_object();object->add_volume(cube,false);object->add_instance();
    object->config.set_key_value("support_crossbrace_width_overrides",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_pillar_style_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"style-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* saved=reopened.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(saved);CHECK(saved->value==encoded);
    const auto legacy=(temp.path()/"style-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);const auto* old_saved=old.objects.front()->config.get().option<ConfigOptionString>("support_crossbrace_width_overrides");REQUIRE(old_saved);CHECK(old_saved->value==encoded);
}

TEST_CASE("SLA independently dimensioned native top connecting section retains the original terminal and real seam", "[Model][SLA]")
{
    const auto maximum=sla::head_connector_nominal_diameters(.3,.5,1.,45);REQUIRE(maximum[0]>.2);REQUIRE(maximum[1]>.2);
    const double lower=.7*maximum[0],upper=.8*maximum[1];
    const auto original=sla::pinhead(.3,.5,1.,45,0);
    const auto shaped=sla::pinhead(.3,.5,1.,45,0,lower,upper);
    REQUIRE(shaped.vertices.size()==original.vertices.size()+90);REQUIRE(shaped.indices.size()==original.indices.size()+180);
    for(size_t i=0;i<original.vertices.size();++i)CHECK(shaped.vertices[i].isApprox(original.vertices[i],1.e-7));
    for(size_t i=0;i<90;++i)CHECK(shaped.vertices[original.vertices.size()+i].head<2>().norm()==Catch::Approx((i<45?lower:upper)/2.).margin(1.e-6));
    CHECK(std::abs(its_volume(shaped))<std::abs(its_volume(original)));
    CHECK(sla::pinhead(.3,.5,1.,45,0,1.5*maximum[0]+.1,upper).indices.empty());
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(12,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto before=baseline->head_width_report();REQUIRE(before.heads.size()==2);const auto chosen=before.heads.front();
    const double d0=chosen.connector_lower_max*.7,d1=chosen.connector_upper_max*.8;
    REQUIRE(d0>=.1);REQUIRE(d1>=.1);REQUIRE(sla::edit_head_connector_request(cfg.manual_head_widths,chosen.contact,d0,d1));
    const auto encoded=sla::serialize_head_width_requests(cfg.manual_head_widths);REQUIRE(encoded.rfind("v4 ",0)==0);
    std::vector<sla::HeadWidthRequest> decoded;REQUIRE(sla::parse_head_width_requests(encoded,decoded));REQUIRE(decoded.size()==1);
    CHECK(decoded.front().width==-1.);CHECK(decoded.front().connector_lower==Catch::Approx(d0));CHECK(decoded.front().connector_upper==Catch::Approx(d1));
    REQUIRE(sla::edit_head_shape_request(decoded,chosen.contact,1));REQUIRE(sla::edit_head_width_request(decoded,chosen.contact,.5));
    REQUIRE(sla::edit_head_width_request(decoded,chosen.contact,std::nullopt));REQUIRE(sla::edit_head_shape_request(decoded,chosen.contact,0));REQUIRE(decoded.size()==1);
    REQUIRE(sla::edit_head_connector_request(decoded,chosen.contact,0.,0.));CHECK(decoded.empty());
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto after=modified->head_width_report();REQUIRE(after.applied==1);CHECK_FALSE(after.blocked);REQUIRE(after.heads.size()==2);
    for(const auto& old:before.heads){
        const auto found=std::find_if(after.heads.begin(),after.heads.end(),[&](const auto& h){return h.id==old.id;});REQUIRE(found!=after.heads.end());
        CHECK(found->contact.isApprox(old.contact,1e-7));CHECK(found->direction.isApprox(old.direction,1e-7));
        CHECK(found->width==Catch::Approx(old.width));CHECK(found->penetration==Catch::Approx(old.penetration));CHECK(found->tip_shape==old.tip_shape);
        CHECK(found->connector_lower==Catch::Approx(old.id==chosen.id?d0:old.connector_lower));
        CHECK(found->connector_upper==Catch::Approx(old.id==chosen.id?d1:old.connector_upper));
    }
    CHECK(std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(baseline->retrieve_mesh(sla::MeshType::Support))));
    REQUIRE(sla::edit_head_connector_request(cfg.manual_head_widths,chosen.contact,1.5*chosen.connector_lower_max+.1,d1));
    const auto blocked=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(blocked);
    CHECK(blocked->head_width_report().blocked);CHECK(blocked->head_width_report().applied==0);
    CHECK(std::abs(its_volume(blocked->retrieve_mesh(sla::MeshType::Support)))==Catch::Approx(std::abs(its_volume(baseline->retrieve_mesh(sla::MeshType::Support)))).margin(.0001));
    Model project;auto* object=project.add_object();object->add_volume(cube,false);
    auto* instance=object->add_instance();instance->set_offset(Vec3d(35,25,0));object->sla_support_points=pts;object->sla_points_status=sla::PointsStatus::UserModified;
    object->config.set_key_value("support_manual_head_widths",new ConfigOptionString(encoded));
    const Vec3d world=instance->get_matrix()*chosen.contact;
    ScopedSlic3rTemporaryDir temp("entropy_connector_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"connector-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    auto check_reopened=[&](Model& model){
        REQUIRE(model.objects.size()==1);const auto* restored=model.objects.front();REQUIRE(restored->instances.size()==1);
        const auto* value=restored->config.get().option<ConfigOptionString>("support_manual_head_widths");REQUIRE(value);
        std::vector<sla::HeadWidthRequest> requests;REQUIRE(sla::parse_head_width_requests(value->value,requests));REQUIRE(requests.size()==1);
        CHECK(requests.front().connector_lower==Catch::Approx(d0));CHECK(requests.front().connector_upper==Catch::Approx(d1));
        REQUIRE((restored->instances.front()->get_matrix()*requests.front().contact-world).norm()<.001);
    };
    check_reopened(reopened);
    const auto legacy=(temp.path()/"connector-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));check_reopened(old);
}

TEST_CASE("SLA native expanded connecting section requires real model and component disjoint clearance", "[Model][SLA]")
{
    sla::Head profile(.5,.3,1.,.25);const auto nominal=sla::head_connector_nominal_diameters(.3,.5,1.);
    const auto original_head=sla::get_mesh(profile,45);
    profile.connector_lower=1.2*nominal[0];profile.connector_upper=1.15*nominal[1];
    const auto expanded_head=sla::get_mesh(profile,45);
    const auto shells=sla::head_connector_added_solids(profile);REQUIRE(shells.size()==3);
    double added_volume=0.;
    for(auto shell:shells){its_merge_vertices(shell);its_remove_degenerate_faces(shell);REQUIRE_FALSE(shell.indices.empty());added_volume+=std::abs(its_volume(shell));}
    CHECK(added_volume==Catch::Approx(std::abs(its_volume(expanded_head))-std::abs(its_volume(original_head))).margin(.0001));
    const auto cube=make_cube(20,20,10);
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    // The original two-head fixture creates an actual neighboring straight
    // brace. The expanded material intersects it, and must be rejected.
    const sla::SupportPoints crowded{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(12,10,0),.3f,false)};
    const auto crowded_base=sla::SupportTree::create(sla::SupportableMesh(cube.its,crowded,cfg));REQUIRE(crowded_base);
    const auto crowded_heads=crowded_base->head_width_report();REQUIRE(crowded_heads.heads.size()==2);
    const auto crowd_head=crowded_heads.heads.front();
    REQUIRE(sla::edit_head_connector_request(cfg.manual_head_widths,crowd_head.contact,1.2*crowd_head.connector_lower_max,1.15*crowd_head.connector_upper_max));
    const auto crowded_rejected=sla::SupportTree::create(sla::SupportableMesh(cube.its,crowded,cfg));REQUIRE(crowded_rejected);
    CHECK(crowded_rejected->head_width_report().blocked);CHECK(crowded_rejected->head_width_report().applied==0);
    CHECK(std::abs(its_volume(crowded_rejected->retrieve_mesh(sla::MeshType::Support)))==Catch::Approx(std::abs(its_volume(crowded_base->retrieve_mesh(sla::MeshType::Support)))).margin(.0001));
    // Separately prove an unobstructed, actual single direct head accepts
    // enlargement, with the same real geometry/obstacle review.
    cfg.manual_head_widths.clear();
    // The native tree deliberately adds stabilizing pillars/links above
    // its 15 mm solo height limit even for one point. Keep this positive
    // fixture below that real threshold, matching the actual GUI fixture.
    cfg.object_elevation_mm=5.;
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false)};
    const auto baseline=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(baseline);
    const auto before=baseline->head_width_report();REQUIRE(before.heads.size()==1);const auto chosen=before.heads.front();
    const auto base_members=baseline->member_clearance_report();REQUIRE(base_members.members==1);REQUIRE(base_members.pillars==1);
    const double d0=chosen.connector_lower_max*1.2,d1=chosen.connector_upper_max*1.15;
    REQUIRE(sla::edit_head_connector_request(cfg.manual_head_widths,chosen.contact,d0,d1));
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto report=modified->head_width_report();REQUIRE(report.applied==1);CHECK_FALSE(report.blocked);REQUIRE(report.heads.size()==1);
    for(const auto& h:report.heads)if(h.id==chosen.id){
        CHECK(h.contact.isApprox(chosen.contact,1.e-7));CHECK(h.direction.isApprox(chosen.direction,1.e-7));
        CHECK(h.width==Catch::Approx(chosen.width));CHECK(h.penetration==Catch::Approx(chosen.penetration));
        CHECK(h.connector_lower==Catch::Approx(d0));CHECK(h.connector_upper==Catch::Approx(d1));
    }
    CHECK(std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(baseline->retrieve_mesh(sla::MeshType::Support))));
    auto* builder=dynamic_cast<sla::SupportTreeBuilder*>(modified.get());REQUIRE(builder);
    const auto& heads=builder->actual_completed_heads();const auto actual=std::find_if(heads.begin(),heads.end(),[&](const auto& h){return size_t(h.id)==chosen.id;});REQUIRE(actual!=heads.end());
    REQUIRE(actual->pillar_id>=0);
    const auto direct=builder->member_clearance_report();
    const auto linked=std::find_if(direct.inspections.begin(),direct.inspections.end(),[&](const auto& row){return row.member.kind==sla::SupportMemberKind::Pillar&&(row.member.start-actual->junction_point()).norm()<.001;});
    REQUIRE(linked!=direct.inspections.end());
    const auto connector=sla::head_connector_solid(*actual);REQUIRE(connector.vertices.size()==180);REQUIRE(connector.indices.size()==356);
    CHECK(builder->verify_head_connector_expansion(sla::IndexedMesh(cube.its),*actual));
    // An actual small solid at the real expanded outer ring is not a
    // fabricated collision flag. The complete connector must reject it.
    auto obstacle=make_cube(.04,.04,.04);const Vec3f point=connector.vertices[45];
    obstacle.translate(point.x()-.02f,point.y()-.02f,point.z()-.02f);
    auto blocked_model=cube;blocked_model.merge(obstacle);
    CHECK_FALSE(builder->verify_head_connector_expansion(sla::IndexedMesh(blocked_model.its),*actual));
    REQUIRE(sla::edit_head_connector_request(cfg.manual_head_widths,chosen.contact,1.5*chosen.connector_lower_max+.1,d1));
    const auto rejected=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(rejected);
    CHECK(rejected->head_width_report().blocked);CHECK(rejected->head_width_report().applied==0);
}

TEST_CASE("SLA native cone cylindrical and square independent contact terminals have distinct actual geometry and saved physical contact", "[Model][SLA]")
{
    const auto round=sla::pinhead(.3,.5,1.,45,0);
    const auto cone=sla::pinhead(.3,.5,1.,45,2);
    const auto cyl=sla::pinhead(.3,.5,1.,45,3);
    const auto square=sla::pinhead(.3,.5,1.,45,4);
    REQUIRE_FALSE(round.vertices.empty());
    for(const auto* m:{&cone,&cyl,&square}){
        REQUIRE(m->vertices.size()==round.vertices.size());CHECK(m->indices==round.indices);
        CHECK(m->vertices.back().isApprox(round.vertices.back(),1e-7));
        CHECK(std::abs(its_volume(*m))>0.);
        CHECK(std::abs(its_volume(*m)-its_volume(round))>1.e-5);
    }
    const size_t center=round.vertices.size()-1;
    const float z=round.vertices.back().z();
    REQUIRE(center>=90);
    const float cr=cyl.vertices[center-45].head<2>().norm();
    REQUIRE(cr>0.);
    for(size_t i=center-45;i<center;++i){
        CHECK(cone.vertices[i].z()==round.vertices[i].z());
        CHECK(cone.vertices[i].head<2>().norm()<=round.vertices[i].head<2>().norm()+1.e-6);
        CHECK(cyl.vertices[i].z()==z);CHECK(cyl.vertices[i].head<2>().norm()==Catch::Approx(cr).margin(1.e-6));
        CHECK(square.vertices[i].z()==z);
        CHECK(std::abs(square.vertices[i].x())+std::abs(square.vertices[i].y())==Catch::Approx(cr).margin(1.e-6));
    }
    for(size_t k=0;k<4;++k)CHECK(square.vertices[center-45+k*45/4].head<2>().norm()==Catch::Approx(cr).margin(1.e-6));
    CHECK(std::abs(its_volume(square))<std::abs(its_volume(cyl)));
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(12,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(original);
    const auto before=original->head_width_report();REQUIRE(before.heads.size()==2);const auto chosen=before.heads.front();
    std::string encoded;
    for(int shape=2;shape<=4;++shape){
        cfg.manual_head_widths.clear();REQUIRE(sla::edit_head_shape_request(cfg.manual_head_widths,chosen.contact,shape));
        encoded=sla::serialize_head_width_requests(cfg.manual_head_widths);REQUIRE(encoded.rfind("v3 ",0)==0);
        std::vector<sla::HeadWidthRequest> decoded;REQUIRE(sla::parse_head_width_requests(encoded,decoded));REQUIRE(decoded.size()==1);
        CHECK(decoded.front().tip_shape==shape);CHECK(decoded.front().width==-1.);
        auto invalid=encoded;invalid.replace(0,2,"v2");CHECK_FALSE(sla::parse_head_width_requests(invalid,decoded));
        const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
        const auto after=modified->head_width_report();REQUIRE(after.applied==1);CHECK_FALSE(after.blocked);REQUIRE(after.heads.size()==before.heads.size());
        for(const auto& old:before.heads){
            const auto found=std::find_if(after.heads.begin(),after.heads.end(),[&](const auto& h){return h.id==old.id;});REQUIRE(found!=after.heads.end());
            CHECK(found->contact.isApprox(old.contact,1e-7));CHECK(found->direction.isApprox(old.direction,1e-7));
            CHECK(found->width==Catch::Approx(old.width));CHECK(found->penetration==Catch::Approx(old.penetration));
            CHECK(found->tip_shape==(old.id==chosen.id?shape:0));
        }
        CHECK(std::abs(its_volume(modified->retrieve_mesh(sla::MeshType::Support))-its_volume(original->retrieve_mesh(sla::MeshType::Support)))>1.e-5);
    }
    Model project;auto* object=project.add_object();object->add_volume(cube,false);
    auto* instance=object->add_instance();instance->set_offset(Vec3d(35,25,0));object->sla_support_points=pts;object->sla_points_status=sla::PointsStatus::UserModified;
    object->config.set_key_value("support_manual_head_widths",new ConfigOptionString(encoded));
    const Vec3d world=instance->get_matrix()*chosen.contact;
    ScopedSlic3rTemporaryDir temp("entropy_flat_tip_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto path=(temp.path()/"terminal-native.3mf").string();StoreParams sp;sp.path=path.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    auto check_reopened=[&](Model& model){
        REQUIRE(model.objects.size()==1);const auto* restored=model.objects.front();REQUIRE(restored->instances.size()==1);
        const auto* value=restored->config.get().option<ConfigOptionString>("support_manual_head_widths");REQUIRE(value);
        std::vector<sla::HeadWidthRequest> requests;REQUIRE(sla::parse_head_width_requests(value->value,requests));REQUIRE(requests.size()==1);
        CHECK(requests.front().tip_shape==4);CHECK(requests.front().width==-1.);
        REQUIRE((restored->instances.front()->get_matrix()*requests.front().contact-world).norm()<.001);
    };
    check_reopened(reopened);
    const auto legacy=(temp.path()/"terminal-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));check_reopened(old);
}

TEST_CASE("SLA independent manually saved native head widths reroute atomically and keep the original tree when unverified", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,10);
    const sla::SupportPoints pts{sla::SupportPoint(Vec3f(6,10,0),.3f,false),sla::SupportPoint(Vec3f(12,10,0),.3f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=18.;cfg.ground_facing_only=true;
    cfg.head_front_radius_mm=.3;cfg.head_penetration_mm=.25;cfg.head_width_mm=1.;cfg.head_back_radius_mm=.5;
    const auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(original);
    const auto before=original->head_width_report();REQUIRE(before.heads.size()==2);
    const auto chosen=before.heads.front();const double requested=chosen.width+.3;
    REQUIRE(sla::edit_head_width_request(cfg.manual_head_widths,chosen.contact,requested));
    const auto encoded=sla::serialize_head_width_requests(cfg.manual_head_widths);REQUIRE_FALSE(encoded.empty());
    std::vector<sla::HeadWidthRequest> decoded;REQUIRE(sla::parse_head_width_requests(encoded,decoded));REQUIRE(decoded.size()==1);
    CHECK(decoded[0].contact.isApprox(chosen.contact));CHECK(decoded[0].width==Catch::Approx(requested));
    CHECK_FALSE(sla::parse_head_width_requests(encoded+" trailing",decoded));CHECK(decoded.size()==1);
    CHECK_FALSE(sla::edit_head_width_request(decoded,chosen.contact,5.1));
    const auto modified=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,cfg));REQUIRE(modified);
    const auto after=modified->head_width_report();CHECK(after.requested==1);REQUIRE(after.applied==1);CHECK_FALSE(after.blocked);
    REQUIRE(after.heads.size()==before.heads.size());
    for(const auto& old:before.heads){
        const auto found=std::find_if(after.heads.begin(),after.heads.end(),[&](const auto& h){return h.id==old.id;});REQUIRE(found!=after.heads.end());
        CHECK(found->contact.isApprox(old.contact,1e-7));CHECK(found->front_diameter==Catch::Approx(old.front_diameter));CHECK(found->back_diameter==Catch::Approx(old.back_diameter));CHECK(found->penetration==Catch::Approx(old.penetration));
        CHECK(found->width==Catch::Approx(old.id==chosen.id?requested:old.width));
        CHECK(found->exposed_length==Catch::Approx(old.id==chosen.id?old.exposed_length+.3:old.exposed_length));
    }
    // A distinct unmatched requested point cannot change even an otherwise
    // valid request. The complete prior native support geometry is retained.
    auto blocked_cfg=cfg;blocked_cfg.manual_head_widths.push_back({Vec3d(700,700,700),2.});
    const auto blocked=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,blocked_cfg));REQUIRE(blocked);
    const auto blocked_report=blocked->head_width_report();CHECK(blocked_report.blocked);CHECK(blocked_report.requested==2);CHECK(blocked_report.applied==0);
    CHECK(std::abs(its_volume(blocked->retrieve_mesh(sla::MeshType::Support)))==Catch::Approx(std::abs(its_volume(original->retrieve_mesh(sla::MeshType::Support)))).margin(.01));
    auto automatic_cfg=cfg;automatic_cfg.head_widths_manual_contacts=false;
    const auto automatic=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,automatic_cfg));REQUIRE(automatic);CHECK(automatic->head_width_report().blocked);CHECK(automatic->head_width_report().applied==0);
    auto low=cfg;low.object_elevation_mm=3.;low.manual_head_widths.clear();
    const auto low_original=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,low));REQUIRE(low_original);
    const auto low_heads=low_original->head_width_report();REQUIRE_FALSE(low_heads.heads.empty());
    REQUIRE(sla::edit_head_width_request(low.manual_head_widths,low_heads.heads.front().contact,5.));
    const auto low_attempt=sla::SupportTree::create(sla::SupportableMesh(cube.its,pts,low));REQUIRE(low_attempt);
    CHECK(low_attempt->head_width_report().blocked);CHECK(low_attempt->head_width_report().applied==0);
    CHECK(std::abs(its_volume(low_attempt->retrieve_mesh(sla::MeshType::Support)))==Catch::Approx(std::abs(its_volume(low_original->retrieve_mesh(sla::MeshType::Support)))).margin(.01));
    REQUIRE(sla::edit_head_width_request(decoded,chosen.contact,std::nullopt));CHECK(decoded.empty());

    Model project;auto* object=project.add_object();object->add_volume(cube,false);object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->replace_sla_support_points(pts);object->config.set_key_value("support_manual_head_widths",new ConfigOptionString(encoded));
    ScopedSlic3rTemporaryDir temp("entropy_head_width_3mf");project.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const std::string native=(temp.path()/"native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool is_bbl=false,is_orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&is_bbl,&is_orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* value=reopened.objects.front()->config.get().option<ConfigOptionString>("support_manual_head_widths");REQUIRE(value);CHECK(value->value==encoded);
    const std::string legacy=(temp.path()/"legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&project,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));REQUIRE(old.objects.size()==1);
    const auto* old_value=old.objects.front()->config.get().option<ConfigOptionString>("support_manual_head_widths");REQUIRE(old_value);CHECK(old_value->value==encoded);
}

TEST_CASE("SLA individual pillar reduction preserves real component connections and refuses detached joints", "[Model][SLA]")
{
    auto source=make_cube(20,20,2);source.translate(0.f,0.f,25.f);const sla::IndexedMesh model(source.its);
    const Vec3d a(0,0,0),b(6,0,0);
    const auto axis=sla::crossbrace_axis_key(a,a+Vec3d(0,0,10));REQUIRE(axis);
    std::vector<sla::CrossbraceWidthOverride> requests;REQUIRE(sla::edit_crossbrace_width_override(requests,*axis,75));
    const auto encoded=sla::serialize_crossbrace_width_overrides(requests);REQUIRE(encoded.rfind("v2 ",0)==0);
    std::vector<sla::CrossbraceWidthOverride> parsed;REQUIRE(sla::parse_crossbrace_width_overrides(encoded,parsed));REQUIRE(parsed.size()==1);CHECK(parsed[0].percent==75);
    CHECK_FALSE(sla::parse_crossbrace_width_overrides("v1 1 0 0 0 0 0 10000 75",parsed));
    const auto diagonal=sla::crossbrace_axis_key(a,b+Vec3d(0,0,5));REQUIRE(diagonal);CHECK_FALSE(sla::edit_crossbrace_width_override(parsed,*diagonal,75));
    auto fixture=[&](sla::SupportTreeBuilder& builder){
        const auto first=builder.add_pillar(a,10.,1.),other=builder.add_pillar(b,10.,1.);
        builder.add_pillar_base(first,1.5,2.);builder.add_pillar_base(other,1.5,2.);
        builder.add_bridge(a+Vec3d(0,0,4),b+Vec3d(0,0,4),.5);
    };
    sla::SupportTreeBuilder before,after;fixture(before);fixture(after);
    after.apply_pillar_width_overrides(model,requests,.2);
    REQUIRE_FALSE(before.merge_and_cleanup().indices.empty());REQUIRE_FALSE(after.merge_and_cleanup().indices.empty());
    const auto report=after.member_clearance_report();CHECK(report.pillar_width_overrides_requested==1);REQUIRE(report.pillar_width_overrides_applied==1);
    CHECK(report.pillars==2);CHECK(report.bridges==1);
    for(const auto& row:report.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar){
        const auto key=sla::crossbrace_axis_key(row.member.start,row.member.end);REQUIRE(key);
        CHECK(row.member.start_radius==Catch::Approx(*key==*axis?.75:1.));
    }
    CHECK(std::abs(its_volume(after.retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(before.retrieve_mesh(sla::MeshType::Support)))-.1);
    const auto old_layers=before.slice({7.f},0.f),new_layers=after.slice({7.f},0.f);REQUIRE(old_layers.size()==1);REQUIRE(new_layers.size()==1);
    auto area=[](const auto& p){double value=0.;for(const auto& poly:p)value+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;return value;};
    CHECK(area(new_layers.front())<area(old_layers.front())-.1);
    // The next real off-axis rod overlaps only the old outer shell, not
    // the candidate 50% cylinder. A request must not detach it.
    sla::SupportTreeBuilder unsafe;unsafe.add_pillar(a,10.,1.);unsafe.add_bridge(Vec3d(.9,0,4),Vec3d(2,0,4),.12);
    REQUIRE(sla::edit_crossbrace_width_override(requests,*axis,50));unsafe.apply_pillar_width_overrides(model,requests,.2);
    REQUIRE_FALSE(unsafe.merge_and_cleanup().indices.empty());const auto rejected=unsafe.member_clearance_report();
    CHECK(rejected.pillar_width_overrides_requested==1);CHECK(rejected.pillar_width_overrides_applied==0);
    for(const auto& row:rejected.inspections)if(row.member.kind==sla::SupportMemberKind::Pillar)CHECK(row.member.start_radius==Catch::Approx(1.));
}

TEST_CASE("SLA individual crossbrace override metadata is bounded and axis keyed", "[Model][SLA]")
{
    const auto first=sla::crossbrace_axis_key(Vec3d(1,2,-3),Vec3d(4,5,-6));
    REQUIRE(first);
    CHECK(sla::crossbrace_axis_key(Vec3d(4,5,-6),Vec3d(1,2,-3))==first);
    CHECK_FALSE(sla::crossbrace_axis_key(Vec3d::Zero(),Vec3d::Zero()).has_value());
    const auto second=sla::crossbrace_axis_key(Vec3d(1,2,-3),Vec3d(4,5,-7));
    REQUIRE(second);
    CHECK(*first!=*second);
    std::vector<sla::CrossbraceWidthOverride> values;
    REQUIRE(sla::edit_crossbrace_width_override(values,*first,150));
    REQUIRE(sla::edit_crossbrace_width_override(values,*second,100));
    REQUIRE(sla::edit_crossbrace_width_override(values,*first,125));
    REQUIRE(values.size()==2);
    const auto encoded=sla::serialize_crossbrace_width_overrides(values);
    std::vector<sla::CrossbraceWidthOverride> decoded;
    REQUIRE(sla::parse_crossbrace_width_overrides(encoded,decoded));
    REQUIRE(decoded.size()==2);
    CHECK(decoded[0].axis==*first);
    CHECK(decoded[0].percent==125);
    CHECK(decoded[1].axis==*second);
    CHECK(decoded[1].percent==100);
    CHECK_FALSE(sla::parse_crossbrace_width_overrides(encoded+" trailing",decoded));
    CHECK_FALSE(sla::parse_crossbrace_width_overrides("v1 65",decoded));
    CHECK_FALSE(sla::parse_crossbrace_width_overrides("v1 1 0 0 0 0 0 0 120",decoded));
    CHECK_FALSE(sla::parse_crossbrace_width_overrides("v1 2 0 0 0 1 1 1 100 0 0 0 1 1 1 150",decoded));
    CHECK(decoded.size()==2); // malformed input does not partially alter existing data
    CHECK_FALSE(sla::edit_crossbrace_width_override(decoded,*first,151));
    REQUIRE(sla::edit_crossbrace_width_override(decoded,*first,0));
    REQUIRE(decoded.size()==1);
    CHECK(decoded.front().axis==*second);
    REQUIRE(sla::parse_crossbrace_width_overrides("",decoded));
    CHECK(decoded.empty());
    for(int i=1;i<=64;++i) {
        const auto key=sla::crossbrace_axis_key(Vec3d(i,0,0),Vec3d(i,0,1));
        REQUIRE(key);
        REQUIRE(sla::edit_crossbrace_width_override(decoded,*key,110));
    }
    const auto extra=sla::crossbrace_axis_key(Vec3d(65,0,0),Vec3d(65,0,1));
    REQUIRE(extra);
    CHECK_FALSE(sla::edit_crossbrace_width_override(decoded,*extra,110));
    CHECK(decoded.size()==64);

    std::vector<sla::CrossbraceAxisKey> suppression;
    REQUIRE(sla::add_crossbrace_suppression(suppression,*first));
    CHECK_FALSE(sla::add_crossbrace_suppression(suppression,*first));
    REQUIRE(sla::add_crossbrace_suppression(suppression,*second));
    const auto encoded_suppression=sla::serialize_crossbrace_suppressions(suppression);
    std::vector<sla::CrossbraceAxisKey> roundtrip;
    REQUIRE(sla::parse_crossbrace_suppressions(encoded_suppression,roundtrip));
    CHECK(roundtrip==suppression);
    CHECK_FALSE(sla::parse_crossbrace_suppressions(encoded_suppression+" trailing",roundtrip));
    CHECK_FALSE(sla::parse_crossbrace_suppressions("v1 65",roundtrip));
    CHECK(roundtrip==suppression);

    using Kind=sla::SupportMemberKind;
    const sla::SupportMember a{Vec3d(0,0,0),Vec3d(0,0,10),.5,.5,Kind::Pillar};
    const sla::SupportMember b{Vec3d(4,0,0),Vec3d(4,0,10),.5,.5,Kind::Pillar};
    const sla::SupportMember x{Vec3d(0,0,2),Vec3d(4,0,8),.5,.5,Kind::Crossbridge};
    const sla::SupportMember y{Vec3d(0,0,8),Vec3d(4,0,2),.5,.5,Kind::Crossbridge};
    const auto kx=sla::crossbrace_axis_key(x.start,x.end),ky=sla::crossbrace_axis_key(y.start,y.end);
    REQUIRE(kx);REQUIRE(ky);
    const std::vector<sla::SupportMember> members{a,b,x,y};
    CHECK((sla::plan_crossbrace_suppressions(members,{*kx,*ky})==std::vector<size_t>{2}));
    CHECK((sla::plan_crossbrace_suppressions(members,{*ky,*kx})==std::vector<size_t>{3}));
    CHECK(sla::plan_crossbrace_suppressions({a,b,x},{*kx}).empty());
    CHECK(sla::plan_crossbrace_suppressions({a,b,x,x},{*kx}).empty());
    CHECK(sla::plan_crossbrace_suppressions({a,a,b,x,y},{*kx}).empty());
    auto manual=y;manual.kind=Kind::ManualCrossbridge;
    CHECK(sla::plan_crossbrace_suppressions({a,b,x,manual},{*kx}).empty());
    auto outside=y;outside.end.z()=-1.;
    CHECK(sla::plan_crossbrace_suppressions({a,b,x,outside},{*kx}).empty());
}

TEST_CASE("SLA repeated pillar connections are atomic and regenerate real separated links", "[Model][SLA]")
{
    using sla::SupportMember;using sla::SupportMemberKind;
    const auto cube=make_cube(20,20,4);
    sla::IndexedMesh mesh(cube.its);
    const SupportMember first{Vec3d(4,10,-22),Vec3d(4,10,-2),.5,.5,SupportMemberKind::Pillar};
    const SupportMember second{Vec3d(12,10,-22),Vec3d(12,10,-2),.5,.5,SupportMemberKind::Pillar};
    const auto k1=sla::crossbrace_axis_key(first.start,first.end),k2=sla::crossbrace_axis_key(second.start,second.end);
    REQUIRE(k1);REQUIRE(k2);
    const sla::ManualCrossbraceLink base{*k1,*k2,20,70,80};
    std::vector<sla::ManualCrossbraceLink> stored;
    REQUIRE(sla::add_manual_crossbrace_series(stored,base,first,second,mesh,2,15,PI/4,20.,-19.,.5));
    REQUIRE(stored.size()==2);
    CHECK(stored[0].first_height==20);CHECK(stored[1].first_height==35);
    CHECK(stored[0].second_height==70);CHECK(stored[1].second_height==85);
    const auto encoded=sla::serialize_manual_crossbrace_links(stored);
    CHECK_FALSE(sla::add_manual_crossbrace_series(stored,base,first,second,mesh,2,15,PI/4,20.,-19.,.5));
    CHECK(sla::serialize_manual_crossbrace_links(stored)==encoded);
    std::vector<sla::ManualCrossbraceLink> bad;
    CHECK_FALSE(sla::add_manual_crossbrace_series(bad,base,first,second,mesh,3,15,PI/4,20.,-19.,.5));
    CHECK(bad.empty());
    CHECK_FALSE(sla::add_manual_crossbrace_series(bad,base,first,second,mesh,2,2,PI/4,20.,-19.,.5));
    CHECK(bad.empty());
    auto near=second;near.start.z()+=20.;near.end.z()+=20.;
    auto obstructed=base;obstructed.second=*sla::crossbrace_axis_key(near.start,near.end);
    CHECK_FALSE(sla::add_manual_crossbrace_series(bad,obstructed,first,near,mesh,2,10,PI/4,40.,-19.,.5));
    CHECK(bad.empty());
    sla::SupportTreeConfig cfg;
    cfg.object_elevation_mm=18.;cfg.head_front_radius_mm=.4;cfg.head_back_radius_mm=.5;
    cfg.head_width_mm=2.5;cfg.head_penetration_mm=.25;cfg.ground_facing_only=true;
    cfg.pillar_connection_mode=sla::PillarConnectionMode::cross;cfg.max_pillar_link_distance_mm=10.;cfg.max_bridge_length_mm=20.;
    sla::SupportPoints contacts{sla::SupportPoint(Vec3f(6,10,0),.4f,false),sla::SupportPoint(Vec3f(12,10,0),.4f,false)};
    auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(original);
    const auto baseline=original->member_clearance_report();
    std::vector<SupportMember> pillars;
    for(const auto& row:baseline.inspections)if(row.member.kind==SupportMemberKind::Pillar)pillars.push_back(row.member);
    REQUIRE(pillars.size()>=2);
    const auto p1=sla::crossbrace_axis_key(pillars[0].start,pillars[0].end),p2=sla::crossbrace_axis_key(pillars[1].start,pillars[1].end);
    REQUIRE(p1);REQUIRE(p2);
    REQUIRE(sla::add_manual_crossbrace_series(cfg.manual_crossbrace_links,{*p1,*p2,24,74,70},
        pillars[0],pillars[1],mesh,2,14,cfg.bridge_slope,cfg.max_bridge_length_mm,-18.+cfg.base_height_mm,.5));
    auto generated=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(generated);
    const auto report=generated->member_clearance_report();
    CHECK(report.manual_links_requested==2);CHECK(report.manual_links_applied==2);
    CHECK(report.manual_crossbridges==2);CHECK(report.crossbridges==baseline.crossbridges);
    CHECK(its_volume(generated->retrieve_mesh(sla::MeshType::Support))>its_volume(original->retrieve_mesh(sla::MeshType::Support))+.01);
}

TEST_CASE("SLA manual pillar connection uses actual endpoints and real generated support mesh", "[Model][SLA]")
{
    using sla::SupportMember;
    using sla::SupportMemberKind;
    const SupportMember pa{Vec3d(0,0,0),Vec3d(0,0,20),.5,.5,SupportMemberKind::Pillar};
    const SupportMember pb{Vec3d(6,0,0),Vec3d(6,0,20),.5,.5,SupportMemberKind::Pillar};
    const auto ka=sla::crossbrace_axis_key(pa.start,pa.end),kb=sla::crossbrace_axis_key(pb.start,pb.end);
    REQUIRE(ka);REQUIRE(kb);
    std::vector<sla::ManualCrossbraceLink> specs;
    REQUIRE(sla::add_manual_crossbrace_link(specs,{*ka,*kb,23,79,80}));
    REQUIRE(specs.size()==1);
    CHECK_FALSE(sla::add_manual_crossbrace_link(specs,{*kb,*ka,79,23,90}));
    const auto encoded=sla::serialize_manual_crossbrace_links(specs);
    std::vector<sla::ManualCrossbraceLink> decoded;
    REQUIRE(sla::parse_manual_crossbrace_links(encoded,decoded));
    REQUIRE(decoded.size()==1);
    CHECK(decoded[0].first==*ka);
    CHECK(decoded[0].second==*kb);
    CHECK(decoded[0].first_height==23);
    CHECK(decoded[0].second_height==79);
    CHECK(decoded[0].diameter_percent==80);
    CHECK_FALSE(sla::parse_manual_crossbrace_links(encoded+" extra",decoded));
    CHECK(decoded.size()==1);
    const auto rod=sla::make_manual_crossbrace(decoded[0],pa,pb,PI/4,20.,1.);
    REQUIRE(rod);
    CHECK(rod->kind==SupportMemberKind::ManualCrossbridge);
    CHECK((rod->start-Vec3d(6,0,15.8)).norm()<1.e-8);
    CHECK((rod->end-Vec3d(0,0,4.6)).norm()<1.e-8);
    CHECK(rod->start_radius==Catch::Approx(.4));
    const SupportMember brace{Vec3d(6,0,14),Vec3d(10,0,10),.45,.45,SupportMemberKind::Crossbridge};
    const auto kc=sla::crossbrace_axis_key(brace.start,brace.end);REQUIRE(kc);
    sla::ManualCrossbraceLink branch_spec{*ka,*kc,10,50,80};
    std::vector<sla::ManualCrossbraceLink> branch_rows;
    REQUIRE(sla::add_manual_crossbrace_link(branch_rows,branch_spec));
    const auto v2=sla::serialize_manual_crossbrace_links(branch_rows);
    CHECK(v2.rfind("v2 ",0)==0);std::vector<sla::ManualCrossbraceLink> branch_roundtrip;
    REQUIRE(sla::parse_manual_crossbrace_links(v2,branch_roundtrip));CHECK(branch_roundtrip.size()==1);
    CHECK_FALSE(sla::parse_manual_crossbrace_links("v1"+v2.substr(2),branch_roundtrip));
    const auto branch=sla::make_manual_crossbrace(branch_spec,pa,brace,PI/4,20.,1.);
    REQUIRE(branch);CHECK((branch->start-Vec3d(8,0,12)).norm()<1e-8);
    CHECK((branch->end-Vec3d(0,0,2)).norm()<1e-8);CHECK(branch->start_radius==Catch::Approx(.36));
    CHECK(sla::manual_branch_clear(*branch,{pa,brace},*ka,*kc));
    const SupportMember blocker{Vec3d(4,0,0),Vec3d(4,0,20),.5,.5,SupportMemberKind::Pillar};
    CHECK_FALSE(sla::manual_branch_clear(*branch,{pa,brace,blocker},*ka,*kc));
    CHECK_FALSE(sla::manual_branch_clear(*branch,{pa,brace,brace},*ka,*kc));
    const SupportMember lower_brace{Vec3d(0,4,6),Vec3d(4,4,2),.5,.5,SupportMemberKind::Crossbridge};
    const auto kd=sla::crossbrace_axis_key(lower_brace.start,lower_brace.end);REQUIRE(kd);
    const sla::ManualCrossbraceLink dual_spec{*kc,*kd,50,50,60};
    std::vector<sla::ManualCrossbraceLink> dual_rows;
    REQUIRE(sla::add_manual_crossbrace_link(dual_rows,dual_spec));
    const auto v3=sla::serialize_manual_crossbrace_links(dual_rows);
    CHECK(v3.rfind("v3 ",0)==0);
    std::vector<sla::ManualCrossbraceLink> dual_roundtrip;
    REQUIRE(sla::parse_manual_crossbrace_links(v3,dual_roundtrip));REQUIRE(dual_roundtrip.size()==1);
    CHECK_FALSE(sla::parse_manual_crossbrace_links("v2"+v3.substr(2),dual_roundtrip));
    const auto dual=sla::make_manual_crossbrace(dual_spec,brace,lower_brace,PI/4,20.,1.);
    REQUIRE(dual);CHECK((dual->start-Vec3d(8,0,12)).norm()<1.e-8);CHECK((dual->end-Vec3d(2,4,4)).norm()<1.e-8);
    CHECK(sla::manual_branch_clear(*dual,{brace,lower_brace},*kc,*kd));
    const SupportMember obstructing{Vec3d(5,2,0),Vec3d(5,2,20),.5,.5,SupportMemberKind::Pillar};
    CHECK_FALSE(sla::manual_branch_clear(*dual,{brace,lower_brace,obstructing},*kc,*kd));
    CHECK_FALSE(sla::manual_branch_clear(*dual,{brace,lower_brace,lower_brace},*kc,*kd));
    auto manual_target=lower_brace;manual_target.kind=SupportMemberKind::ManualCrossbridge;
    CHECK_FALSE(sla::make_manual_crossbrace(dual_spec,brace,manual_target,PI/4,20.,1.).has_value());
    auto explicit_dependent=dual_spec;explicit_dependent.second_manual=true;
    const auto dependent_geometry=sla::make_manual_crossbrace(explicit_dependent,brace,manual_target,PI/4,20.,1.);
    REQUIRE(dependent_geometry);CHECK((dependent_geometry->start-dual->start).norm()<1.e-8);
    CHECK_FALSE(sla::make_manual_crossbrace(explicit_dependent,brace,lower_brace,PI/4,20.,1.).has_value());
    std::vector<sla::ManualCrossbraceLink> dependents;REQUIRE(sla::add_manual_crossbrace_link(dependents,explicit_dependent));
    const auto dependent_v5=sla::serialize_manual_crossbrace_links(dependents);CHECK(dependent_v5.rfind("v5 ",0)==0);
    std::vector<sla::ManualCrossbraceLink> dependent_roundtrip;REQUIRE(sla::parse_manual_crossbrace_links(dependent_v5,dependent_roundtrip));
    REQUIRE(dependent_roundtrip.size()==1);
    CHECK(((dependent_roundtrip[0].first_manual&&dependent_roundtrip[0].first==*kd)||(dependent_roundtrip[0].second_manual&&dependent_roundtrip[0].second==*kd)));
    CHECK_FALSE(sla::parse_manual_crossbrace_links("v4"+dependent_v5.substr(2),dependent_roundtrip));
    auto invalid_dependency=explicit_dependent;invalid_dependency.first_manual=true;
    std::vector<sla::ManualCrossbraceLink> rejected_dependencies;CHECK_FALSE(sla::add_manual_crossbrace_link(rejected_dependencies,invalid_dependency));

    auto split_spec=decoded[0];split_spec.joint_percent=50;split_spec.joint_offset_um={0,1000,0};
    std::vector<sla::ManualCrossbraceLink> split_rows;REQUIRE(sla::add_manual_crossbrace_link(split_rows,split_spec));
    const auto v4=sla::serialize_manual_crossbrace_links(split_rows);CHECK(v4.rfind("v4 ",0)==0);
    std::vector<sla::ManualCrossbraceLink> split_roundtrip;REQUIRE(sla::parse_manual_crossbrace_links(v4,split_roundtrip));
    REQUIRE(split_roundtrip.size()==1);CHECK(split_roundtrip[0].joint_percent==50);
    CHECK((split_roundtrip[0].joint_offset_um==std::array<int,3>{0,1000,0}));
    CHECK_FALSE(sla::parse_manual_crossbrace_links("v3"+v4.substr(2),split_roundtrip));
    CHECK_FALSE(sla::make_manual_crossbrace(split_spec,pa,pb,PI/4,20.,1.).has_value());
    const auto split_path=sla::make_split_manual_crossbrace(split_spec,pa,pb,PI/4,20.,1.);
    REQUIRE(split_path);CHECK(((*split_path)[0].start-rod->start).norm()<1.e-8);
    CHECK(((*split_path)[1].end-rod->end).norm()<1.e-8);
    CHECK(((*split_path)[0].end-(*split_path)[1].start).norm()<1.e-8);
    CHECK(((*split_path)[0].end-(rod->start+rod->end)*.5-Vec3d(0,1,0)).norm()<1.e-8);
    auto invalid_split=split_spec;invalid_split.joint_offset_um={0,3500,0};
    CHECK_FALSE(sla::make_split_manual_crossbrace(invalid_split,pa,pb,PI/4,20.,1.).has_value());
    invalid_split=split_spec;invalid_split.joint_offset_um={0,0,3000};invalid_split.joint_percent=20;
    CHECK_FALSE(sla::make_split_manual_crossbrace(invalid_split,pa,pb,PI/4,20.,1.).has_value());
    CHECK_FALSE(sla::make_split_manual_crossbrace(split_spec,pa,brace,PI/4,20.,1.).has_value());
    auto far_preview=make_cube(1,1,1);far_preview.translate(100,100,100);
    const sla::IndexedMesh safe_preview_mesh(far_preview.its);
    const auto good_preview=sla::preview_manual_crossbrace(split_spec,pa,pb,safe_preview_mesh,PI/4,20.,1.,.5);
    REQUIRE(good_preview.geometry_valid);CHECK(good_preview.model_clear);REQUIRE(good_preview.sections.size()==2);
    REQUIRE(good_preview.model_clear_by_section.size()==2);CHECK(good_preview.model_clear_by_section[0]);CHECK(good_preview.model_clear_by_section[1]);
    CHECK(good_preview.total_length_mm==Catch::Approx(((*split_path)[0].end-(*split_path)[0].start).norm()+((*split_path)[1].end-(*split_path)[1].start).norm()));
    CHECK((good_preview.sections[0].end-good_preview.sections[1].start).norm()<1.e-8);
    const auto straight_preview=sla::preview_manual_crossbrace(decoded[0],pa,pb,safe_preview_mesh,PI/4,20.,1.,.5);
    REQUIRE(straight_preview.geometry_valid);REQUIRE(straight_preview.sections.size()==1);CHECK(straight_preview.model_clear);
    CHECK(straight_preview.total_length_mm==Catch::Approx((rod->end-rod->start).norm()));
    auto obstruction=make_cube(2,2,2);obstruction.translate(2,0,9);
    const sla::IndexedMesh preview_blocker(obstruction.its);
    const auto blocked_preview=sla::preview_manual_crossbrace(split_spec,pa,pb,preview_blocker,PI/4,20.,1.,.5);
    REQUIRE(blocked_preview.geometry_valid);CHECK_FALSE(blocked_preview.model_clear);
    CHECK_FALSE(sla::preview_manual_crossbrace(invalid_split,pa,pb,safe_preview_mesh,PI/4,20.,1.,.5).geometry_valid);
    CHECK_FALSE(sla::preview_manual_crossbrace(decoded[0],pa,pb,safe_preview_mesh,PI/4,20.,1.,-1.).geometry_valid);

    CHECK_FALSE(sla::make_manual_crossbrace(decoded[0],pa,pb,PI/4,5.,1.).has_value());
    CHECK_FALSE(sla::make_manual_crossbrace(decoded[0],pa,pb,PI/4,20.,5.).has_value());
    auto level=decoded[0];level.second_height=level.first_height;
    CHECK_FALSE(sla::make_manual_crossbrace(level,pa,pb,PI/4,20.,1.).has_value());
    auto edited=decoded;
    REQUIRE(sla::add_manual_crossbrace_link(edited,{*ka,*kb,24,78,90}));
    const auto before_edit=sla::serialize_manual_crossbrace_links(edited);
    CHECK_FALSE(sla::replace_manual_crossbrace_link(edited,0,{*kb,*ka,78,24,70}));
    CHECK_FALSE(sla::replace_manual_crossbrace_link(edited,2,{*ka,*kb,20,80,70}));
    CHECK_FALSE(sla::replace_manual_crossbrace_link(edited,0,{*ka,*ka,20,80,70}));
    CHECK(sla::serialize_manual_crossbrace_links(edited)==before_edit);
    REQUIRE(sla::replace_manual_crossbrace_link(edited,0,{*kb,*ka,80,22,70}));
    REQUIRE(edited.size()==2);
    CHECK(edited[0].first==*ka);CHECK(edited[0].first_height==22);
    CHECK(edited[0].second_height==80);CHECK(edited[0].diameter_percent==70);
    CHECK(edited[1].first_height==24);CHECK(edited[1].diameter_percent==90);
    const auto moved=sla::make_manual_crossbrace(edited[0],pa,pb,PI/4,20.,1.);
    REQUIRE(moved);
    CHECK((moved->start-Vec3d(6,0,16.)).norm()<1.e-8);
    CHECK((moved->end-Vec3d(0,0,4.4)).norm()<1.e-8);
    CHECK(moved->start_radius==Catch::Approx(.35));

    auto cube=make_cube(20,20,4);
    sla::SupportPoints contacts{sla::SupportPoint(Vec3f(6,10,0),.4f,false),
        sla::SupportPoint(Vec3f(12,10,0),.4f,false)};
    sla::SupportTreeConfig cfg;
    cfg.object_elevation_mm=18.;cfg.head_front_radius_mm=.4;cfg.head_back_radius_mm=.5;
    cfg.head_width_mm=1.;cfg.head_penetration_mm=.25;cfg.ground_facing_only=true;
    cfg.pillar_connection_mode=sla::PillarConnectionMode::cross;
    cfg.max_pillar_link_distance_mm=10.;cfg.max_bridge_length_mm=20.;
    auto original=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));
    REQUIRE(original);
    const auto baseline=original->member_clearance_report();
    REQUIRE(baseline.pillars>=2);
    const sla::SupportMemberInspection* first=nullptr;
    const sla::SupportMemberInspection* second=nullptr;
    std::optional<SupportMember> desired;
    sla::IndexedMesh mesh(cube.its);
    for(const auto& a:baseline.inspections) {
        if(a.member.kind!=SupportMemberKind::Pillar)continue;
        for(const auto& b:baseline.inspections) {
            if(b.member.kind!=SupportMemberKind::Pillar)continue;
            const auto k1=sla::crossbrace_axis_key(a.member.start,a.member.end),k2=sla::crossbrace_axis_key(b.member.start,b.member.end);
            if(!k1 || !k2 || !(*k1<*k2))continue;
            auto candidate=sla::make_manual_crossbrace({*k1,*k2,23,79,80},a.member,b.member,PI/4,20.,-17.);
            if(candidate && sla::crossbrace_envelope_clear(mesh,candidate->start,candidate->end,candidate->start_radius,.5)) {
                first=&a;second=&b;desired=candidate;break;
            }
        }
        if(desired)break;
    }
    REQUIRE(first);REQUIRE(second);REQUIRE(desired);
    REQUIRE(sla::add_manual_crossbrace_link(cfg.manual_crossbrace_links,
        {*sla::crossbrace_axis_key(first->member.start,first->member.end),
         *sla::crossbrace_axis_key(second->member.start,second->member.end),23,79,80}));
    auto linked=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));
    REQUIRE(linked);
    const auto report=linked->member_clearance_report();
    CHECK(report.manual_links_requested==1);
    REQUIRE(report.manual_links_applied==1);
    CHECK(report.manual_crossbridges==1);
    CHECK(report.crossbridges==baseline.crossbridges);
    const auto actual=std::find_if(report.inspections.begin(),report.inspections.end(),[](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge;
    });
    REQUIRE(actual!=report.inspections.end());
    CHECK((actual->member.start-desired->start).norm()<1.e-6);
    CHECK((actual->member.end-desired->end).norm()<1.e-6);
    CHECK(actual->member.start_radius==Catch::Approx(desired->start_radius));
    CHECK(its_volume(linked->retrieve_mesh(sla::MeshType::Support))>
        its_volume(original->retrieve_mesh(sla::MeshType::Support))+.01);
    auto revised=cfg.manual_crossbrace_links.front();
    const auto original_spec=revised;
    if(revised.first_height<revised.second_height)--revised.first_height;else --revised.second_height;
    revised.diameter_percent=70;
    REQUIRE(sla::replace_manual_crossbrace_link(cfg.manual_crossbrace_links,0,revised));
    auto revised_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));
    REQUIRE(revised_tree);
    const auto revised_report=revised_tree->member_clearance_report();
    REQUIRE(revised_report.manual_links_applied==1);
    CHECK(revised_report.manual_crossbridges==1);
    CHECK(revised_report.crossbridges==baseline.crossbridges);
    const auto revised_member=std::find_if(revised_report.inspections.begin(),revised_report.inspections.end(),[](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge;
    });
    REQUIRE(revised_member!=revised_report.inspections.end());
    CHECK(revised_member->member.start_radius==Catch::Approx(actual->member.start_radius*0.875));
    CHECK((revised_member->member.end-actual->member.end).norm()>1.e-3);
    CHECK(its_volume(revised_tree->retrieve_mesh(sla::MeshType::Support))<
        its_volume(linked->retrieve_mesh(sla::MeshType::Support)));
    std::vector<sla::ManualCrossbraceLink> roundtrip;
    REQUIRE(sla::parse_manual_crossbrace_links(sla::serialize_manual_crossbrace_links(cfg.manual_crossbrace_links),roundtrip));
    REQUIRE(roundtrip.size()==1);
    CHECK(roundtrip[0].diameter_percent==70);
    CHECK(roundtrip[0].first_height==revised.first_height);
    CHECK(roundtrip[0].second_height==revised.second_height);
    REQUIRE(sla::replace_manual_crossbrace_link(cfg.manual_crossbrace_links,0,original_spec));
    cfg.manual_crossbrace_links[0].first[0]+=100;cfg.manual_crossbrace_links[0].first[3]+=100;
    auto unmatched=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));
    REQUIRE(unmatched);
    const auto rejected=unmatched->member_clearance_report();
    CHECK(rejected.manual_links_requested==1);
    CHECK(rejected.manual_links_applied==0);
    CHECK(rejected.manual_crossbridges==0);
    CHECK(rejected.crossbridges==baseline.crossbridges);
    // Find a true generated pillar-to-crossbrace route in the actual native
    // tree, then verify real regeneration and geometry-keyed persistence.
    std::vector<SupportMember> original_members;
    for(const auto& row:baseline.inspections)original_members.push_back(row.member);
    std::optional<sla::ManualCrossbraceLink> selected_branch;
    std::optional<SupportMember> selected_geometry;
    for(const auto& a:original_members)for(const auto& b:original_members){
        if(a.kind!=SupportMemberKind::Pillar||b.kind!=SupportMemberKind::Crossbridge)continue;
        const auto akey=sla::crossbrace_axis_key(a.start,a.end),bkey=sla::crossbrace_axis_key(b.start,b.end);
        if(!akey||!bkey)continue;
        for(int h1=10;h1<=90&&!selected_branch;h1+=5)for(int h2=10;h2<=90&&!selected_branch;h2+=5){
            const sla::ManualCrossbraceLink spec{*akey,*bkey,h1,h2,50};
            auto candidate=sla::make_manual_crossbrace(spec,a,b,PI/4,20.,-17.);
            if(candidate&&sla::manual_branch_clear(*candidate,original_members,*akey,*bkey)&&
               sla::crossbrace_envelope_clear(mesh,candidate->start,candidate->end,candidate->start_radius,.5)){
                selected_branch=spec;selected_geometry=candidate;
            }
        }
    }
    REQUIRE(selected_branch);REQUIRE(selected_geometry);
    cfg.manual_crossbrace_links.clear();REQUIRE(sla::add_manual_crossbrace_link(cfg.manual_crossbrace_links,*selected_branch));
    auto branched=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(branched);
    const auto actual_branch=branched->member_clearance_report();
    REQUIRE(actual_branch.manual_links_applied==1);CHECK(actual_branch.crossbridges==baseline.crossbridges);
    auto found=std::find_if(actual_branch.inspections.begin(),actual_branch.inspections.end(),[](const auto& row){return row.member.kind==SupportMemberKind::ManualCrossbridge;});
    REQUIRE(found!=actual_branch.inspections.end());
    CHECK((found->member.start-selected_geometry->start).norm()<1e-6);CHECK((found->member.end-selected_geometry->end).norm()<1e-6);
    CHECK(found->member.start_radius==Catch::Approx(selected_geometry->start_radius));
    CHECK(its_volume(branched->retrieve_mesh(sla::MeshType::Support))>its_volume(original->retrieve_mesh(sla::MeshType::Support))+.01);
    // Select two original automatic members in the same real generated tree.
    std::optional<sla::ManualCrossbraceLink> dual_join;
    std::optional<SupportMember> dual_geometry;
    for(const auto& a:original_members)for(const auto& b:original_members){
        if(dual_join||a.kind!=SupportMemberKind::Crossbridge||b.kind!=SupportMemberKind::Crossbridge)continue;
        const auto ka2=sla::crossbrace_axis_key(a.start,a.end),kb2=sla::crossbrace_axis_key(b.start,b.end);
        if(!ka2||!kb2||!(*ka2<*kb2))continue;
        for(int h1=10;h1<=90&&!dual_join;h1+=5)for(int h2=10;h2<=90&&!dual_join;h2+=5){
            const sla::ManualCrossbraceLink spec{*ka2,*kb2,h1,h2,50};
            const auto candidate=sla::make_manual_crossbrace(spec,a,b,PI/4,20.,-17.);
            if(candidate&&sla::manual_branch_clear(*candidate,original_members,*ka2,*kb2)&&
               sla::crossbrace_envelope_clear(mesh,candidate->start,candidate->end,candidate->start_radius,.5)){
                dual_join=spec;dual_geometry=candidate;
            }
        }
    }
    REQUIRE(dual_join);REQUIRE(dual_geometry);
    cfg.manual_crossbrace_links.clear();REQUIRE(sla::add_manual_crossbrace_link(cfg.manual_crossbrace_links,*dual_join));
    const auto joined=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(joined);
    const auto dual_report=joined->member_clearance_report();
    REQUIRE(dual_report.manual_links_applied==1);CHECK(dual_report.manual_crossbridges==1);CHECK(dual_report.crossbridges==baseline.crossbridges);
    const auto actual_dual=std::find_if(dual_report.inspections.begin(),dual_report.inspections.end(),[](const auto& row){return row.member.kind==SupportMemberKind::ManualCrossbridge;});
    REQUIRE(actual_dual!=dual_report.inspections.end());
    CHECK((actual_dual->member.start-dual_geometry->start).norm()<1.e-6);CHECK((actual_dual->member.end-dual_geometry->end).norm()<1.e-6);
    CHECK(its_volume(joined->retrieve_mesh(sla::MeshType::Support))>its_volume(original->retrieve_mesh(sla::MeshType::Support))+.01);
    // Find a two-leg downward route between actual generated pillars, with
    // a nonzero transverse control-joint offset and clearance against all
    // previously generated straight members and the actual model.
    std::optional<sla::ManualCrossbraceLink> split_request;
    std::optional<std::array<SupportMember,2>> split_geometry;
    const std::array<std::array<int,3>,4> offsets={{{0,1500,0},{0,-1500,0},{1500,0,0},{-1500,0,0}}};
    for(const auto& a:original_members)for(const auto& b:original_members){
        if(split_request||a.kind!=SupportMemberKind::Pillar||b.kind!=SupportMemberKind::Pillar)continue;
        const auto akey=sla::crossbrace_axis_key(a.start,a.end),bkey=sla::crossbrace_axis_key(b.start,b.end);
        if(!akey||!bkey||!(*akey<*bkey))continue;
        for(int h1=10;h1<=90&&!split_request;h1+=5)for(int h2=10;h2<=90&&!split_request;h2+=5)for(const auto& off:offsets){
            sla::ManualCrossbraceLink spec{*akey,*bkey,h1,h2,50};spec.joint_percent=50;spec.joint_offset_um=off;
            const auto path=sla::make_split_manual_crossbrace(spec,a,b,PI/4,20.,-17.);
            bool clear=path.has_value();
            if(path)for(const auto& leg:*path)clear=clear&&sla::manual_branch_clear(leg,original_members,*akey,*bkey)&&
                sla::crossbrace_envelope_clear(mesh,leg.start,leg.end,leg.start_radius,.5);
            if(clear){split_request=spec;split_geometry=path;break;}
        }
    }
    REQUIRE(split_request);REQUIRE(split_geometry);
    cfg.manual_crossbrace_links.clear();REQUIRE(sla::add_manual_crossbrace_link(cfg.manual_crossbrace_links,*split_request));
    const auto split_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(split_tree);
    const auto split_report=split_tree->member_clearance_report();
    REQUIRE(split_report.manual_links_applied==1);CHECK(split_report.manual_crossbridges==2);
    CHECK(split_report.crossbridges==baseline.crossbridges);
    CHECK(split_report.auxiliary_mesh_review.junctions==baseline.auxiliary_mesh_review.junctions+1);
    for(const auto& leg:*split_geometry){
        const auto key=sla::crossbrace_axis_key(leg.start,leg.end);
        CHECK(std::count_if(split_report.inspections.begin(),split_report.inspections.end(),[&](const auto& row){
            return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==key;})==1);
    }
    CHECK(its_volume(split_tree->retrieve_mesh(sla::MeshType::Support))>its_volume(original->retrieve_mesh(sla::MeshType::Support))+.01);
    std::vector<SupportMember> split_members;
    for(const auto& row:split_report.inspections)split_members.push_back(row.member);
    const auto root_keys=sla::actual_manual_root_axes(*split_request,split_members,PI/4,20.,-17.);
    REQUIRE(root_keys);REQUIRE(root_keys->size()==2);
    std::optional<sla::ManualCrossbraceLink> child_request;
    std::optional<SupportMember> child_geometry;
    for(const auto& a:split_members)for(const auto& b:split_members){
        if(child_request||a.kind!=SupportMemberKind::ManualCrossbridge||
           (b.kind!=SupportMemberKind::Pillar&&b.kind!=SupportMemberKind::Crossbridge))continue;
        const auto ak=sla::crossbrace_axis_key(a.start,a.end),bk=sla::crossbrace_axis_key(b.start,b.end);
        if(!ak||!bk||*ak==*bk)continue;
        for(int h1=10;h1<=90&&!child_request;h1+=5)for(int h2=10;h2<=90&&!child_request;h2+=5){
            sla::ManualCrossbraceLink child{*ak,*bk,h1,h2,50};child.first_manual=true;
            const auto route=sla::make_manual_crossbrace(child,a,b,PI/4,20.,-17.);
            if(route&&sla::manual_branch_clear(*route,split_members,*ak,*bk)&&
               sla::crossbrace_envelope_clear(mesh,route->start,route->end,route->start_radius,.5)){
                child_request=child;child_geometry=route;
            }
        }
    }
    REQUIRE(child_request);REQUIRE(child_geometry);
    auto dependency_cfg=cfg;REQUIRE(sla::add_manual_crossbrace_link(dependency_cfg.manual_crossbrace_links,*child_request));
    const auto dependency_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,dependency_cfg));REQUIRE(dependency_tree);
    const auto dependency_report=dependency_tree->member_clearance_report();
    REQUIRE(dependency_report.manual_links_applied==2);CHECK(dependency_report.manual_crossbridges==3);
    const auto child_key=sla::crossbrace_axis_key(child_geometry->start,child_geometry->end);
    REQUIRE(child_key);CHECK(std::count_if(dependency_report.inspections.begin(),dependency_report.inspections.end(),[&](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==child_key;})==1);
    CHECK(its_volume(dependency_tree->retrieve_mesh(sla::MeshType::Support))>its_volume(split_tree->retrieve_mesh(sla::MeshType::Support))+.001);
    std::vector<SupportMember> depended_members;for(const auto& row:dependency_report.inspections)depended_members.push_back(row.member);
    const auto roots_after=sla::actual_manual_root_axes(*split_request,depended_members,PI/4,20.,-17.);
    REQUIRE(roots_after);CHECK(*roots_after==*root_keys);
    CHECK_FALSE(sla::actual_manual_root_axes(*child_request,depended_members,PI/4,20.,-17.).has_value());
    const auto child_axes=sla::actual_manual_connection_axes(dependency_cfg.manual_crossbrace_links[1],depended_members,PI/4,20.,-17.);
    REQUIRE(child_axes);REQUIRE(child_axes->size()==1);CHECK(child_axes->front()==*child_key);
    std::optional<sla::ManualCrossbraceLink> chain_request;
    std::optional<SupportMember> chain_geometry;
    for(const auto& a:depended_members)for(const auto& b:depended_members){
        if(chain_request||a.kind!=SupportMemberKind::ManualCrossbridge||
           sla::crossbrace_axis_key(a.start,a.end)!=child_key||
           (b.kind!=SupportMemberKind::Pillar&&b.kind!=SupportMemberKind::Crossbridge))continue;
        const auto ak=sla::crossbrace_axis_key(a.start,a.end),bk=sla::crossbrace_axis_key(b.start,b.end);
        if(!ak||!bk||*ak==*bk)continue;
        for(int h1=10;h1<=90&&!chain_request;h1+=5)for(int h2=10;h2<=90&&!chain_request;h2+=5){
            sla::ManualCrossbraceLink chain{*ak,*bk,h1,h2,50};chain.first_manual=true;chain.chain_anchor=true;
            const auto route=sla::make_manual_crossbrace(chain,a,b,PI/4,20.,-17.);
            if(route&&sla::manual_branch_clear(*route,depended_members,*ak,*bk)&&
               sla::crossbrace_envelope_clear(mesh,route->start,route->end,route->start_radius,.5)){
                chain_request=chain;chain_geometry=route;
            }
        }
    }
    REQUIRE(chain_request);REQUIRE(chain_geometry);
    auto chain_cfg=dependency_cfg;REQUIRE(sla::add_manual_crossbrace_link(chain_cfg.manual_crossbrace_links,*chain_request));
    const auto encoded_chain=sla::serialize_manual_crossbrace_links(chain_cfg.manual_crossbrace_links);
    CHECK(encoded_chain.rfind("v6 ",0)==0);
    std::vector<sla::ManualCrossbraceLink> chain_parsed;REQUIRE(sla::parse_manual_crossbrace_links(encoded_chain,chain_parsed));
    REQUIRE(chain_parsed.size()==3);CHECK(chain_parsed[2].chain_anchor);CHECK_FALSE(chain_parsed[1].chain_anchor);
    CHECK_FALSE(sla::parse_manual_crossbrace_links("v5"+encoded_chain.substr(2),chain_parsed));
    const auto chain_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,chain_cfg));REQUIRE(chain_tree);
    const auto chain_report=chain_tree->member_clearance_report();
    REQUIRE(chain_report.manual_links_applied==3);CHECK(chain_report.manual_crossbridges==4);
    const auto chain_key=sla::crossbrace_axis_key(chain_geometry->start,chain_geometry->end);REQUIRE(chain_key);
    CHECK(std::count_if(chain_report.inspections.begin(),chain_report.inspections.end(),[&](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==chain_key;})==1);
    CHECK(its_volume(chain_tree->retrieve_mesh(sla::MeshType::Support))>its_volume(dependency_tree->retrieve_mesh(sla::MeshType::Support))+.001);
    auto no_middle=chain_cfg;no_middle.manual_crossbrace_links.erase(no_middle.manual_crossbrace_links.begin()+1);
    const auto missing_chain=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,no_middle));REQUIRE(missing_chain);
    const auto missing_chain_report=missing_chain->member_clearance_report();
    CHECK(missing_chain_report.manual_links_requested==2);CHECK(missing_chain_report.manual_links_applied==1);CHECK(missing_chain_report.manual_crossbridges==2);
    auto no_cascade=chain_cfg.manual_crossbrace_links;size_t chain_removed=99;
    CHECK_FALSE(sla::remove_manual_root_with_dependents(no_cascade,0,*root_keys,chain_removed));CHECK(chain_removed==0);
    CHECK(sla::serialize_manual_crossbrace_links(no_cascade)==encoded_chain);
    std::vector<SupportMember> chain_members;for(const auto& row:chain_report.inspections)chain_members.push_back(row.member);
    const auto graph=sla::analyze_manual_support_dependencies(chain_cfg.manual_crossbrace_links,chain_members,PI/4,20.,-17.);
    REQUIRE(graph.complete);CHECK(graph.verified_outputs==3);CHECK(graph.verified_edges==2);REQUIRE(graph.parent.size()==3);
    CHECK_FALSE(graph.parent[0].has_value());CHECK(graph.parent[1]==std::optional<size_t>{0});CHECK(graph.parent[2]==std::optional<size_t>{1});
    REQUIRE(graph.output_axes.size()==3);
    REQUIRE(graph.output_axes[0]);REQUIRE(graph.output_axes[1]);REQUIRE(graph.output_axes[2]);
    CHECK(graph.output_axes[0]->size()==2);CHECK(graph.output_axes[1]->size()==1);CHECK(graph.output_axes[2]->size()==1);
    CHECK(graph.output_axes[0].value()==root_keys.value());CHECK(graph.output_axes[1]->front()==*child_key);CHECK(graph.output_axes[2]->front()==*chain_key);
    const auto middle=chain_cfg.manual_crossbrace_links[1];
    const auto unchanged_subtree=sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,middle,graph,chain_members,mesh,PI/4,20.,-17.,.5);
    INFO("Unchanged geometry check: " << unchanged_subtree.failure_reason << " row " << unchanged_subtree.blocked_request);
    CHECK_FALSE(unchanged_subtree.valid);CHECK(unchanged_subtree.failure_reason=="unchanged");
    sla::ManualSubtreeRelocationPlan moved_subtree;
    std::map<std::string,size_t> blocked_reasons;
    for(int offset=1;offset<=15&&!moved_subtree.valid;++offset)
        for(int a=-offset;a<=offset&&!moved_subtree.valid;++a)
            for(int b=-offset;b<=offset&&!moved_subtree.valid;++b){
                if(std::max(std::abs(a),std::abs(b))!=offset)continue;
                auto proposal=middle;proposal.first_height+=a;proposal.second_height+=b;
                if(proposal.first_height<10||proposal.first_height>90||proposal.second_height<10||proposal.second_height>90)continue;
                moved_subtree=sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,proposal,graph,chain_members,mesh,PI/4,20.,-17.,.5);
                if(!moved_subtree.valid)++blocked_reasons[moved_subtree.failure_reason+" #"+std::to_string(moved_subtree.blocked_request)];
            }
    std::string blocked_details;
    for(const auto& [why,n]:blocked_reasons)blocked_details+=why+"="+std::to_string(n)+"; ";
    INFO("Relocation candidates: " << blocked_details);
    REQUIRE(moved_subtree.valid);CHECK(moved_subtree.moved_requests==2);CHECK(moved_subtree.proposed_rods==2);
    CHECK(moved_subtree.adjusted_descendants<=1);CHECK(moved_subtree.max_anchor_adjustment_percent<=15);
    REQUIRE(moved_subtree.links.size()==3);
    REQUIRE(moved_subtree.preview_rods.size()==2);CHECK(moved_subtree.preview_rods[0].request_index==1);CHECK(moved_subtree.preview_rods[1].request_index==2);
    CHECK(sla::crossbrace_axis_key(moved_subtree.preview_rods[0].before.start,moved_subtree.preview_rods[0].before.end)==graph.output_axes[1]->front());
    CHECK(sla::crossbrace_axis_key(moved_subtree.preview_rods[1].before.start,moved_subtree.preview_rods[1].before.end)==graph.output_axes[2]->front());
    CHECK_FALSE(unchanged_subtree.preview_rods.size());

    CHECK(sla::serialize_manual_crossbrace_links({moved_subtree.links[0]})==sla::serialize_manual_crossbrace_links({chain_cfg.manual_crossbrace_links[0]}));
    CHECK(moved_subtree.links[2].chain_anchor);
    const auto old_chain_anchor=chain_cfg.manual_crossbrace_links[2].first_manual?chain_cfg.manual_crossbrace_links[2].first:chain_cfg.manual_crossbrace_links[2].second;
    const auto new_chain_anchor=moved_subtree.links[2].first_manual?moved_subtree.links[2].first:moved_subtree.links[2].second;
    CHECK(old_chain_anchor!=new_chain_anchor);
    auto moved_cfg=chain_cfg;moved_cfg.manual_crossbrace_links=moved_subtree.links;
    const auto moved_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,moved_cfg));REQUIRE(moved_tree);
    const auto moved_report=moved_tree->member_clearance_report();
    REQUIRE(moved_report.manual_links_applied==3);CHECK(moved_report.manual_crossbridges==4);
    for(const auto& proposed:moved_subtree.preview_rods){
        const auto axis=sla::crossbrace_axis_key(proposed.after.start,proposed.after.end);
        CHECK(std::count_if(moved_report.inspections.begin(),moved_report.inspections.end(),[&](const auto& row){
            return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==axis&&
                std::abs(row.member.start_radius-proposed.after.start_radius)<1.e-6;
        })==1);
    }

    CHECK(std::count_if(moved_report.inspections.begin(),moved_report.inspections.end(),[&](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==std::optional<sla::CrossbraceAxisKey>{new_chain_anchor};})==1);
    // Strengthening the selected root also proportionally updates its actual
    // descendants only, with the same original clearance and rebuild gates.
    sla::ManualSubtreeRelocationPlan scaled_subtree;
    const int desired_diameter=middle.diameter_percent<100?middle.diameter_percent+1:middle.diameter_percent-1;
    for(int offset=0;offset<=15&&!scaled_subtree.valid;++offset)
        for(int a=-offset;a<=offset&&!scaled_subtree.valid;++a)
            for(int b=-offset;b<=offset&&!scaled_subtree.valid;++b){
                if(std::max(std::abs(a),std::abs(b))!=offset)continue;
                auto proposal=middle;proposal.first_height+=a;proposal.second_height+=b;proposal.diameter_percent=desired_diameter;
                if(proposal.first_height<10||proposal.first_height>90||proposal.second_height<10||proposal.second_height>90)continue;
                scaled_subtree=sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,proposal,graph,chain_members,mesh,PI/4,20.,-17.,.5,true);
            }
    REQUIRE(scaled_subtree.valid);CHECK(scaled_subtree.scaled_descendants==1);REQUIRE(scaled_subtree.links.size()==3);
    CHECK(scaled_subtree.links[0].diameter_percent==chain_cfg.manual_crossbrace_links[0].diameter_percent);
    CHECK(scaled_subtree.links[1].diameter_percent==desired_diameter);
    CHECK(scaled_subtree.links[2].diameter_percent==int(std::lround(chain_cfg.manual_crossbrace_links[2].diameter_percent*scaled_subtree.diameter_scale)));
    auto scaled_cfg=chain_cfg;scaled_cfg.manual_crossbrace_links=scaled_subtree.links;
    const auto scaled_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,scaled_cfg));REQUIRE(scaled_tree);
    const auto scaled_report=scaled_tree->member_clearance_report();CHECK(scaled_report.manual_links_applied==3);CHECK(scaled_report.manual_crossbridges==4);
    std::vector<SupportMember> scaled_members;for(const auto& row:scaled_report.inspections)scaled_members.push_back(row.member);
    CHECK(sla::analyze_manual_support_dependencies(scaled_subtree.links,scaled_members,PI/4,20.,-17.).complete);
    // The earlier two-contact fixture has no clearance-proven alternate external
    // route. Add a real third support contact away from the existing pair, with
    // automatic linking radius between the existing pair's and the new distances.
    auto reanchor_contacts=contacts;reanchor_contacts.emplace_back(Vec3f(9,18,0),.4f,false);
    auto extra_cfg=chain_cfg;extra_cfg.max_pillar_link_distance_mm=7.;
    const auto extra_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,reanchor_contacts,extra_cfg));REQUIRE(extra_tree);
    const auto extra_report=extra_tree->member_clearance_report();REQUIRE(extra_report.pillars>=3);REQUIRE(extra_report.manual_links_applied==3);REQUIRE(extra_report.manual_crossbridges==4);
    std::vector<SupportMember> extra_members;for(const auto& row:extra_report.inspections)extra_members.push_back(row.member);
    const auto extra_graph=sla::analyze_manual_support_dependencies(chain_cfg.manual_crossbrace_links,extra_members,PI/4,20.,-17.);
    REQUIRE(extra_graph.complete);
    sla::ManualSubtreeRelocationPlan reanchored;std::map<std::string,size_t> reanchor_rejections;
    const auto external_before=middle.first_manual?middle.second:middle.first;
    const auto parent_before=middle.first_manual?middle.first:middle.second;
    for(const auto& candidate_member:extra_members){
        if(reanchored.valid||(candidate_member.kind!=SupportMemberKind::Pillar&&candidate_member.kind!=SupportMemberKind::Crossbridge))continue;
        const auto key=sla::crossbrace_axis_key(candidate_member.start,candidate_member.end);if(!key||*key==external_before)continue;
        for(int a=10;a<=90&&!reanchored.valid;a+=5)for(int b=10;b<=90&&!reanchored.valid;b+=5){
            auto proposal=middle;auto& external=proposal.first_manual?proposal.second:proposal.first;external=*key;
            proposal.first_height=a;proposal.second_height=b;
            reanchored=sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,proposal,extra_graph,extra_members,mesh,PI/4,20.,-17.,.5,false,true);
            if(!reanchored.valid)++reanchor_rejections[reanchored.failure_reason+" #"+std::to_string(reanchored.blocked_request)];
        }
    }
    std::string reanchor_details;for(const auto& [why,n]:reanchor_rejections)reanchor_details+=why+"="+std::to_string(n)+"; ";INFO("Actual three-contact reanchor candidates: " << reanchor_details);
    REQUIRE(reanchored.valid);REQUIRE(reanchored.links.size()==3);CHECK(reanchored.moved_requests==2);CHECK(reanchored.proposed_rods==2);
    const auto& changed=reanchored.links[1];
    CHECK((changed.first_manual?changed.first:changed.second)==parent_before);
    CHECK((changed.first_manual?changed.second:changed.first)!=external_before);
    CHECK(sla::serialize_manual_crossbrace_links({reanchored.links[0]})==sla::serialize_manual_crossbrace_links({chain_cfg.manual_crossbrace_links[0]}));
    auto reanchored_cfg=extra_cfg;reanchored_cfg.manual_crossbrace_links=reanchored.links;
    const auto reanchored_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,reanchor_contacts,reanchored_cfg));REQUIRE(reanchored_tree);
    const auto reanchored_report=reanchored_tree->member_clearance_report();CHECK(reanchored_report.manual_links_applied==3);CHECK(reanchored_report.manual_crossbridges==4);
    std::vector<SupportMember> reanchored_members;for(const auto& row:reanchored_report.inspections)reanchored_members.push_back(row.member);
    CHECK(sla::analyze_manual_support_dependencies(reanchored.links,reanchored_members,PI/4,20.,-17.).complete);
    const auto reparent_graph=sla::analyze_manual_support_dependencies(reanchored.links,reanchored_members,PI/4,20.,-17.);REQUIRE(reparent_graph.complete);
    const auto reparent_source=reanchored.links[1];const auto old_parent_axis=reparent_source.first_manual?reparent_source.first:reparent_source.second;
    const auto stable_external=reparent_source.first_manual?reparent_source.second:reparent_source.first;
    sla::ManualSubtreeRelocationPlan reparented;
    REQUIRE(reparent_graph.output_axes[0]);
    for(const auto& parent_axis:*reparent_graph.output_axes[0]){
        if(reparented.valid||parent_axis==old_parent_axis)continue;
        for(const auto& member:reanchored_members){
            if(reparented.valid||(member.kind!=SupportMemberKind::Pillar&&member.kind!=SupportMemberKind::Crossbridge))continue;
            const auto external=sla::crossbrace_axis_key(member.start,member.end);if(!external)continue;
            for(int a=10;a<=90&&!reparented.valid;a+=5)for(int b=10;b<=90&&!reparented.valid;b+=5){
                auto proposal=reparent_source;auto& pa=proposal.first_manual?proposal.first:proposal.second;pa=parent_axis;
                auto& ex=proposal.first_manual?proposal.second:proposal.first;ex=*external;proposal.first_height=a;proposal.second_height=b;
                reparented=sla::plan_manual_subtree_relocation(reanchored.links,1,proposal,reparent_graph,reanchored_members,mesh,PI/4,20.,-17.,.5,false,*external!=stable_external,true);
            }
        }
    }
    REQUIRE(reparented.valid);REQUIRE(reparented.links.size()==3);CHECK(reparented.moved_requests==2);CHECK(reparented.proposed_rods==2);
    const auto& parent_changed=reparented.links[1];CHECK((parent_changed.first_manual?parent_changed.first:parent_changed.second)!=old_parent_axis);
    auto reparented_cfg=reanchored_cfg;reparented_cfg.manual_crossbrace_links=reparented.links;
    const auto reparented_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,reanchor_contacts,reparented_cfg));REQUIRE(reparented_tree);
    const auto reparented_report=reparented_tree->member_clearance_report();CHECK(reparented_report.manual_links_applied==3);CHECK(reparented_report.manual_crossbridges==4);
    std::vector<SupportMember> reparented_members;for(const auto& row:reparented_report.inspections)reparented_members.push_back(row.member);
    CHECK(sla::analyze_manual_support_dependencies(reparented.links,reparented_members,PI/4,20.,-17.).complete);
    REQUIRE(reparent_graph.output_axes[2]);auto cyclic=reparent_source;auto& cycle_parent=cyclic.first_manual?cyclic.first:cyclic.second;cycle_parent=reparent_graph.output_axes[2]->front();cyclic.chain_anchor=true;
    const auto rejected_cycle=sla::plan_manual_subtree_relocation(reanchored.links,1,cyclic,reparent_graph,reanchored_members,mesh,PI/4,20.,-17.,.5,false,false,true);
    CHECK_FALSE(rejected_cycle.valid);CHECK(rejected_cycle.failure_reason=="new parent is in affected subtree");

    CHECK_FALSE(sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,middle,graph,chain_members,mesh,PI/4,20.,-17.,.5,false,true).valid);
    auto invalid_diameter=middle;invalid_diameter.diameter_percent=101;
    const auto rejected_scale=sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,invalid_diameter,graph,chain_members,mesh,PI/4,20.,-17.,.5,true);
    CHECK_FALSE(rejected_scale.valid);CHECK(rejected_scale.links.empty());
    auto invalid_root=middle;invalid_root.first_height=0;
    CHECK_FALSE(sla::plan_manual_subtree_relocation(chain_cfg.manual_crossbrace_links,1,invalid_root,graph,chain_members,mesh,PI/4,20.,-17.,.5).valid);

    auto subtree=chain_cfg.manual_crossbrace_links;size_t subtree_removed=0;
    REQUIRE(sla::remove_manual_subtree(subtree,1,graph,subtree_removed));CHECK(subtree_removed==2);REQUIRE(subtree.size()==1);
    CHECK(sla::serialize_manual_crossbrace_links(subtree)==sla::serialize_manual_crossbrace_links(cfg.manual_crossbrace_links));
    auto all_subtree=chain_cfg.manual_crossbrace_links;REQUIRE(sla::remove_manual_subtree(all_subtree,0,graph,subtree_removed));
    CHECK(subtree_removed==3);CHECK(all_subtree.empty());
    auto stale_tree=chain_cfg.manual_crossbrace_links;stale_tree[2].diameter_percent=75;
    const std::string stale_metadata=sla::serialize_manual_crossbrace_links(stale_tree);
    CHECK_FALSE(sla::remove_manual_subtree(stale_tree,0,graph,subtree_removed));CHECK(subtree_removed==0);
    CHECK(sla::serialize_manual_crossbrace_links(stale_tree)==stale_metadata);
    std::vector<SupportMember> missing_members;for(const auto& row:missing_chain_report.inspections)missing_members.push_back(row.member);
    const auto incomplete_graph=sla::analyze_manual_support_dependencies(no_middle.manual_crossbrace_links,missing_members,PI/4,20.,-17.);
    CHECK_FALSE(incomplete_graph.complete);
    auto incomplete_entries=no_middle.manual_crossbrace_links;
    CHECK_FALSE(sla::remove_manual_subtree(incomplete_entries,0,incomplete_graph,subtree_removed));
    CHECK(incomplete_entries.size()==2);


    const auto child_saved=dependency_cfg.manual_crossbrace_links[1];
    std::optional<sla::ManualCrossbraceLink> relocated_spec;
    std::optional<sla::CrossbraceAxisKey> relocated_axis;
    for(int ha=10;ha<=90&&!relocated_spec;ha+=5)for(int hb=10;hb<=90&&!relocated_spec;hb+=5){
        if(ha==child_saved.first_height&&hb==child_saved.second_height)continue;
        auto proposal=child_saved;proposal.first_height=ha;proposal.second_height=hb;
        const auto result=sla::preview_manual_dependent_relocation(child_saved,proposal,depended_members,mesh,PI/4,20.,-17.,.5);
        if(result.source_verified&&result.proposed.geometry_valid&&result.proposed.model_clear&&result.other_members_clear&&
           result.new_axis&&result.old_axis&&result.new_axis!=result.old_axis){relocated_spec=proposal;relocated_axis=result.new_axis;}
    }
    REQUIRE(relocated_spec);REQUIRE(relocated_axis);
    auto duplicate_members=depended_members;
    const auto duplicate=std::find_if(depended_members.begin(),depended_members.end(),[&](const auto& m){return sla::crossbrace_axis_key(m.start,m.end)==child_key;});
    REQUIRE(duplicate!=depended_members.end());duplicate_members.push_back(*duplicate);
    CHECK_FALSE(sla::preview_manual_dependent_relocation(child_saved,*relocated_spec,duplicate_members,mesh,PI/4,20.,-17.,.5).source_verified);
    auto relocation_cfg=dependency_cfg;REQUIRE(sla::replace_manual_crossbrace_link(relocation_cfg.manual_crossbrace_links,1,*relocated_spec));
    const auto relocated_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,relocation_cfg));REQUIRE(relocated_tree);
    const auto relocated_report=relocated_tree->member_clearance_report();
    REQUIRE(relocated_report.manual_links_applied==2);CHECK(relocated_report.manual_crossbridges==3);
    CHECK(std::count_if(relocated_report.inspections.begin(),relocated_report.inspections.end(),[&](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==relocated_axis;})==1);
    CHECK(std::none_of(relocated_report.inspections.begin(),relocated_report.inspections.end(),[&](const auto& row){
        return row.member.kind==SupportMemberKind::ManualCrossbridge&&sla::crossbrace_axis_key(row.member.start,row.member.end)==child_key;}));

    auto cascade=dependency_cfg.manual_crossbrace_links;
    // A separate root remains byte-identical; removing a dependent index
    // or supplying incomplete output axes never mutates the stored metadata.
    REQUIRE(sla::add_manual_crossbrace_link(cascade,decoded[0]));
    const std::string cascade_before=sla::serialize_manual_crossbrace_links(cascade);
    size_t removed=99;
    CHECK_FALSE(sla::remove_manual_root_with_dependents(cascade,1,*root_keys,removed));CHECK(removed==0);
    CHECK_FALSE(sla::remove_manual_root_with_dependents(cascade,0,{root_keys->front()},removed));CHECK(removed==0);
    CHECK(sla::serialize_manual_crossbrace_links(cascade)==cascade_before);
    REQUIRE(sla::remove_manual_root_with_dependents(cascade,0,*root_keys,removed));
    CHECK(removed==2);REQUIRE(cascade.size()==1);
    CHECK(sla::serialize_manual_crossbrace_links(cascade)==sla::serialize_manual_crossbrace_links(decoded));
    auto cascade_only=dependency_cfg.manual_crossbrace_links;
    REQUIRE(sla::remove_manual_root_with_dependents(cascade_only,0,*root_keys,removed));CHECK(cascade_only.empty());CHECK(removed==2);
    CHECK_FALSE(sla::remove_manual_root_with_dependents(cascade_only,0,*root_keys,removed));

    dependency_cfg.manual_crossbrace_links.erase(dependency_cfg.manual_crossbrace_links.begin());
    const auto orphan=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,dependency_cfg));REQUIRE(orphan);
    const auto orphan_report=orphan->member_clearance_report();
    CHECK(orphan_report.manual_links_requested==1);CHECK(orphan_report.manual_links_applied==0);CHECK(orphan_report.manual_crossbridges==0);

    auto merged_spec=*split_request;merged_spec.joint_percent=0;merged_spec.joint_offset_um={0,0,0};
    REQUIRE(sla::replace_manual_crossbrace_link(cfg.manual_crossbrace_links,0,merged_spec));
    CHECK(sla::serialize_manual_crossbrace_links(cfg.manual_crossbrace_links).rfind("v1 ",0)==0);
    const auto merged_tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(merged_tree);
    const auto merged_report=merged_tree->member_clearance_report();
    REQUIRE(merged_report.manual_links_applied==1);CHECK(merged_report.manual_crossbridges==1);
    CHECK(merged_report.auxiliary_mesh_review.junctions==baseline.auxiliary_mesh_review.junctions);


}

TEST_CASE("SLA proposes only redundant automatic crossbraces with verified model penetration", "[Model][SLA]")
{
    auto make_tree=[]{
        sla::SupportTreeBuilder builder;
        builder.add_pillar(Vec3d(0,0,0),20.,.5);
        builder.add_pillar(Vec3d(10,0,0),20.,.5);
        builder.add_crossbridge(Vec3d(0,0,15),Vec3d(10,0,5),.5);
        builder.add_crossbridge(Vec3d(0,0,5),Vec3d(10,0,1),.5);
        return builder;
    };
    auto original=make_tree();REQUIRE_FALSE(original.merged_mesh(12).indices.empty());
    REQUIRE_FALSE(original.merge_and_cleanup().indices.empty());
    const auto review=original.member_clearance_report();
    REQUIRE(review.inspections.size()==4);REQUIRE(review.mesh_steps>=3);
    std::vector<sla::SupportMember> members;for(const auto& row:review.inspections)members.push_back(row.member);
    const auto intersecting=sla::crossbrace_axis_key(Vec3d(0,0,15),Vec3d(10,0,5));
    const auto clear=sla::crossbrace_axis_key(Vec3d(0,0,5),Vec3d(10,0,1));REQUIRE(intersecting);REQUIRE(clear);
    TriangleMesh model=make_cube(2,2,2);model.translate(4.f,-1.f,9.f);
    const auto plan=sla::propose_crossbrace_model_repairs(model,members,review.mesh_steps,{},{});
    CHECK_FALSE(plan.limited);CHECK(plan.eligible==2);CHECK(plan.separated==1);CHECK(plan.exact_attempts==1);
    CHECK(plan.positive==1);CHECK(plan.unverified==0);REQUIRE(plan.recommended.size()==1);
    CHECK(plan.recommended[0].axis==*intersecting);CHECK(plan.recommended[0].overlap_volume_mm3>0.);
    const auto pillar_key=sla::crossbrace_axis_key(Vec3d(0,0,0),Vec3d(0,0,20));REQUIRE(pillar_key);
    const std::vector<sla::ManualCrossbraceLink> manual{{*pillar_key,*intersecting,20,50,80}};
    const auto protected_plan=sla::propose_crossbrace_model_repairs(model,members,review.mesh_steps,manual,{});
    CHECK(protected_plan.protected_branches==1);CHECK(protected_plan.recommended.empty());
    const auto limited=sla::propose_crossbrace_model_repairs(model,members,review.mesh_steps,{},{},0);
    CHECK(limited.limited);CHECK(limited.unverified==1);CHECK(limited.recommended.empty());
    auto no_alternative=members;no_alternative.erase(no_alternative.begin()+3);
    CHECK(sla::propose_crossbrace_model_repairs(model,no_alternative,review.mesh_steps,{},{}).recommended.empty());
    auto repaired=make_tree();repaired.suppress_redundant_crossbraces({*intersecting});REQUIRE_FALSE(repaired.merge_and_cleanup().indices.empty());
    const auto result=repaired.member_clearance_report();
    CHECK(result.crossbrace_suppressions_applied==1);CHECK(result.pillars==2);CHECK(result.crossbridges==1);
    const auto remaining=std::find_if(result.inspections.begin(),result.inspections.end(),[](const auto& m){return m.member.kind==sla::SupportMemberKind::Crossbridge;});
    REQUIRE(remaining!=result.inspections.end());CHECK(sla::crossbrace_axis_key(remaining->member.start,remaining->member.end)==clear);
    CHECK(its_volume(repaired.retrieve_mesh(sla::MeshType::Support))<its_volume(original.retrieve_mesh(sla::MeshType::Support)));
}

TEST_CASE("SLA native print report keeps exposure and tilt times in physical layer order", "[Model][SLA]")
{
    Model model;
    auto* object=model.add_object();
    object->add_volume(make_cube(20,20,4),ModelVolumeType::MODEL_PART,false);
    auto upper=make_cube(10,10,4);
    upper.translate(5.f,5.f,4.f);
    object->add_volume(std::move(upper),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=0.5;
    options.initial_layer_height.value=0.5;
    options.display_width.value=100.;
    options.display_height.value=80.;
    options.display_pixels_x.value=200;
    options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    options.initial_exposure_time.value=20.;
    options.exposure_time.value=4.;
    options.faded_layers.value=4;
    options.fast_tilt_time.value=1.25;
    options.slow_tilt_time.value=3.25;
    options.area_fill.value=3.;
    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});
    print.process();
    print.finalize();
    REQUIRE(print.exposure_stack_ready());
    const auto report=print.print_report();
    const auto& stats=print.print_statistics();
    const auto heights=print.exposure_layer_heights();
    REQUIRE(report.layers.size()==print.print_layers().size());
    REQUIRE(report.layers.size()>10);
    REQUIRE(stats.layers_times.size()==report.layers.size());
    REQUIRE(heights.size()==report.layers.size());
    CHECK(report.objects==1);
    CHECK(report.instances==1);
    CHECK(report.fast_layers+report.slow_layers==report.layers.size());
    REQUIRE(report.fast_layers>0);
    REQUIRE(report.slow_layers>0);
    const auto islands=print.island_report();
    CHECK(report.disconnected_regions==islands.disconnected_regions);
    CHECK(report.affected_layers==islands.affected_layers);
    double volume=0., total=0., peak=0.;
    size_t fast=0, slow=0, disconnected=0;
    const double display_area=print.printer_config().display_width.getFloat()*print.printer_config().display_height.getFloat();
    const double threshold=display_area*print.printer_config().area_fill.getFloat()*0.01;
    const double initial=print.material_config().initial_exposure_time.getFloat();
    const double normal=print.material_config().exposure_time.getFloat();
    const int fade=print.default_object_config().faded_layers.getInt();
    REQUIRE(initial==Catch::Approx(20.));
    REQUIRE(normal==Catch::Approx(4.));
    REQUIRE(fade==4);
    REQUIRE(print.printer_config().fast_tilt_time.getFloat()==Catch::Approx(1.25));
    REQUIRE(print.printer_config().slow_tilt_time.getFloat()==Catch::Approx(3.25));
    for(size_t i=0;i<report.layers.size();++i) {
        const auto& row=report.layers[i];
        double actual_area=0.;
        for(const auto& polygon:print.print_layers()[i].transformed_slices())
            actual_area+=polygon.area()*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(row.area_mm2==Catch::Approx(actual_area).margin(1e-8));
        CHECK(row.z_center_mm==Catch::Approx(heights[i]));
        const bool is_fast=actual_area<=threshold;
        if(is_fast) ++fast; else ++slow;
        const double tilt=is_fast?print.printer_config().fast_tilt_time.getFloat():print.printer_config().slow_tilt_time.getFloat();
        const double exposure=i<3?initial:std::max(normal,initial-double(i-2)*(initial-normal)/double(fade+1));
        const double mechanical=tilt+(is_fast?0.:1.)+5.*row.thickness_mm+.12;
        CHECK(row.cycle_seconds==Catch::Approx(exposure+mechanical));
        CHECK(row.cycle_seconds==Catch::Approx(stats.layers_times[i]));
        volume+=row.area_mm2*row.thickness_mm;
        total+=row.cycle_seconds;
        peak=std::max(peak,row.area_mm2);
        disconnected+=row.island_regions;
    }
    CHECK(fast==report.fast_layers);
    CHECK(slow==report.slow_layers);
    CHECK(disconnected==report.disconnected_regions);
    CHECK(total==Catch::Approx(report.estimated_seconds));
    CHECK(peak==Catch::Approx(report.peak_area_mm2));
    CHECK(volume==Catch::Approx(report.model_volume_mm3+report.support_pad_volume_mm3).margin(1e-3));
    ScopedTemporaryFile file(".zip");
    {
        Zipper zip(file.string(),Zipper::NO_COMPRESSION);
        report.export_zip(zip);
        zip.finalize();
    }
    struct Reader { mz_zip_archive zip{}; ~Reader(){ if(zip.m_pState) close_zip_reader(&zip); } } reader;
    REQUIRE(open_zip_reader(&reader.zip,file.string()));
    REQUIRE(mz_zip_reader_get_num_files(&reader.zip)==3);
    auto read=[&](const char* name) {
        size_t size=0;
        auto* bytes=mz_zip_reader_extract_file_to_heap(&reader.zip,name,&size,0);
        REQUIRE(bytes!=nullptr);
        std::string result(static_cast<const char*>(bytes),size);
        mz_free(bytes);
        return result;
    };
    const auto summary=read("summary.csv");
    const auto layers=read("layers.csv");
    CHECK(summary.find("exposure_layers,"+std::to_string(report.layers.size())+",count")!=std::string::npos);
    CHECK(summary.find("disconnected_regions,"+std::to_string(report.disconnected_regions)+",count")!=std::string::npos);
    CHECK(layers.find("layer,z_center_mm,thickness_mm,merged_area_mm2,estimated_cycle_seconds,island_regions,island_area_mm2")==0);
    CHECK(size_t(std::count(layers.begin(),layers.end(),'\n'))==report.layers.size()+1);
    std::istringstream csv(layers);
    csv.imbue(std::locale::classic());
    std::string line;
    REQUIRE(bool(std::getline(csv,line)));
    for (size_t i=0;i<report.layers.size();++i) {
        REQUIRE(bool(std::getline(csv,line)));
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream values(line);
        values.imbue(std::locale::classic());
        size_t number=0, regions=0;
        double z=0., thickness=0., area=0., time=0., island_area=0.;
        REQUIRE(bool(values>>number>>z>>thickness>>area>>time>>regions>>island_area));
        CHECK(number==i+1);
        CHECK(z==Catch::Approx(report.layers[i].z_center_mm).margin(1e-6));
        CHECK(thickness==Catch::Approx(report.layers[i].thickness_mm).margin(1e-6));
        CHECK(area==Catch::Approx(report.layers[i].area_mm2).margin(1e-6));
        CHECK(time==Catch::Approx(report.layers[i].cycle_seconds).margin(1e-6));
        CHECK(regions==report.layers[i].island_regions);
        CHECK(island_area==Catch::Approx(report.layers[i].island_area_mm2).margin(1e-6));
    }
    CHECK(read("README.txt").find("not a printer job")!=std::string::npos);
    // The existing exposure manifest must use the same fixed indexed times.
    ScopedTemporaryFile exposure_file(".zip");
    {
        Zipper zip(exposure_file.string(),Zipper::NO_COMPRESSION);
        print.export_exposure_stack(zip);
        zip.finalize();
    }
    Reader exposure_reader;
    REQUIRE(open_zip_reader(&exposure_reader.zip,exposure_file.string()));
    size_t byte_count=0;
    auto* manifest_bytes=mz_zip_reader_extract_file_to_heap(&exposure_reader.zip,"layers.csv",&byte_count,0);
    REQUIRE(manifest_bytes!=nullptr);
    std::string manifest(static_cast<const char*>(manifest_bytes),byte_count);
    mz_free(manifest_bytes);
    std::istringstream exposure_csv(manifest);
    REQUIRE(bool(std::getline(exposure_csv,line)));
    for (size_t i=0;i<report.layers.size();++i) {
        REQUIRE(bool(std::getline(exposure_csv,line)));
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream values(line);
        values.imbue(std::locale::classic());
        size_t number=0;
        double z=0., thickness=0., time=0.;
        std::string image;
        REQUIRE(bool(values>>number>>z>>thickness>>time>>image));
        CHECK(number==i+1);
        CHECK(time==Catch::Approx(report.layers[i].cycle_seconds).margin(1e-6));
    }
}


TEST_CASE("SLA wall screening measures thin solid and hollow material with reciprocal rays", "[Model][SLA]")
{
    auto slab=make_cube(10,10,0.4);
    const auto thin=sla::assess_wall_thickness(slab.its,1.);
    REQUIRE(thin.evaluated);
    CHECK_FALSE(thin.limited);
    CHECK(thin.samples==slab.its.indices.size()*4);
    CHECK(thin.sampled_faces==slab.its.indices.size());
    CHECK(thin.measured==thin.samples);
    CHECK(thin.thin>0);
    CHECK(thin.thin<thin.measured);
    CHECK(thin.min_measured_mm==Catch::Approx(0.4).margin(1e-4));
    REQUIRE_FALSE(thin.findings.empty());
    CHECK(thin.findings.front().thickness_mm==Catch::Approx(0.4).margin(1e-4));
    CHECK(thin.risk_markers.size()==thin.thin);
    const auto thick_mesh=make_cube(5,5,5);
    const auto thick=sla::assess_wall_thickness(thick_mesh.its,1.);
    CHECK(thick.samples==thick.measured);
    CHECK(thick.thin==0);
    CHECK(thick.risk_markers.empty());
    CHECK(thick.min_measured_mm==Catch::Approx(5.).margin(1e-4));

    // The cavity faces point toward the air; reciprocal rays must measure
    // resin thickness, not the interior void or whole outer dimension.
    auto shell=make_cube(10,10,10);
    auto cavity=make_cube(9.2,9.2,9.2);
    cavity.translate(0.4f,0.4f,0.4f);
    for (auto& f:cavity.its.indices) std::swap(f[1],f[2]);
    its_merge(shell.its,cavity.its);
    const auto hollow=sla::assess_wall_thickness(shell.its,1.);
    REQUIRE(hollow.evaluated);
    CHECK(hollow.measured==hollow.samples);
    CHECK(hollow.thin==hollow.measured);
    CHECK(hollow.min_measured_mm==Catch::Approx(0.4).margin(1e-4));

    const auto limited=sla::assess_wall_thickness(shell.its,1.,7);
    CHECK(limited.limited);
    CHECK(limited.samples==7);
    CHECK(limited.measured+limited.uncertain==7);
    CHECK(limited.sampled_faces<shell.its.indices.size());
    indexed_triangle_set open;
    open.vertices={Vec3f(0,0,0),Vec3f(10,0,0),Vec3f(0,10,0)};
    open.indices.emplace_back(0,1,2);
    const auto ambiguous=sla::assess_wall_thickness(open,1.);
    CHECK(ambiguous.evaluated);
    CHECK(ambiguous.measured==0);
    CHECK(ambiguous.uncertain==4);
    CHECK(ambiguous.risk_markers.empty());
    open.indices.emplace_back(0,1,3);
    const auto invalid=sla::assess_wall_thickness(open,1.);
    CHECK(invalid.geometry_unavailable);
    CHECK_FALSE(invalid.evaluated);
    CHECK(invalid.invalid_indices==1);
}


TEST_CASE("SLA model slice void connectivity distinguishes sealed cavities and exterior passages", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    const ExPolygon outer=rect(0,0,10,10);
    ExPolygon ring=outer;
    Polygon hole=rect(2,2,6,6).contour;
    hole.reverse();
    ring.holes.push_back(hole);
    const ExPolygons solid{outer}, hollow{ring};
    const auto side=diff_ex(outer,ExPolygons{rect(2,2,6,6),rect(7,4,4,2)});
    auto scan=[](const std::vector<const ExPolygons*>& sections,size_t limit=500000){
        std::vector<SLACavityLayerView> layers;
        for(size_t i=0;i<sections.size();++i) layers.push_back({sections[i],double(i)+0.5,1.});
        return analyze_sla_cavities(layers,limit);
    };
    const auto closed=scan({&solid,&hollow,&hollow,&solid});
    REQUIRE(closed.evaluated);
    CHECK(closed.checked_layers==4);
    CHECK(closed.enclosed_components==1);
    CHECK(closed.inner_void_sections==2);
    CHECK(closed.exterior_connected_inner_sections==0);
    CHECK(closed.temporary_pocket_sections==0);
    CHECK(closed.temporary_pocket_layers==0);
    CHECK(closed.enclosed_volume_mm3==Catch::Approx(72.));
    REQUIRE(closed.findings.size()==1);
    CHECK(closed.findings.front().bottom_z_mm==Catch::Approx(1.));
    CHECK(closed.findings.front().top_z_mm==Catch::Approx(3.));
    CHECK(closed.findings.front().peak_area_mm2==Catch::Approx(36.));
    CHECK(closed.outline_sections==1);
    CHECK_FALSE(closed.outlines_limited);
    CHECK(closed.findings.front().peak_z_mm==Catch::Approx(1.5));
    CHECK(closed.findings.front().peak_section.area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.));
    const auto top=scan({&solid,&hollow,&hollow,&hollow});
    REQUIRE(top.evaluated);
    CHECK(top.enclosed_components==0);
    CHECK(top.exterior_connected_inner_sections==3);
    CHECK(top.outline_sections==0);
    CHECK(top.temporary_pocket_sections==3);
    CHECK(top.temporary_pocket_layers==3);
    CHECK(top.temporary_pocket_peak_area_mm2==Catch::Approx(36.));
    CHECK(top.temporary_pocket_peak_layer==2);
    CHECK(top.temporary_pocket_peak_z_mm==Catch::Approx(1.5));
    CHECK((top.temporary_pocket_affected_layers==std::vector<size_t>{2,3,4}));
    const std::vector<SLACavityLayerView> browsing{{&solid,.5,1.},{&hollow,1.5,1.},{&hollow,2.5,1.},{&hollow,3.5,1.}};
    const auto second=analyze_sla_cavities(browsing,500000,false,3);
    REQUIRE(second.evaluated);
    CHECK(second.temporary_pocket_selected_layer==3);
    CHECK(second.temporary_pocket_selected_z_mm==Catch::Approx(2.5));
    CHECK(second.temporary_pocket_selected_area_mm2==Catch::Approx(36.));
    REQUIRE(second.temporary_pocket_selected_outlines.size()==1);
    CHECK(second.temporary_pocket_selected_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.));
    const auto clear=analyze_sla_cavities(browsing,500000,false,1);
    REQUIRE(clear.evaluated);
    CHECK(clear.temporary_pocket_selected_layer==1);
    CHECK(clear.temporary_pocket_selected_area_mm2==0.);
    CHECK(clear.temporary_pocket_selected_outlines.empty());
    const auto absent=analyze_sla_cavities(browsing,500000,false,9);
    REQUIRE(absent.evaluated);
    CHECK(absent.temporary_pocket_selected_layer==0);
    CHECK(absent.temporary_pocket_selected_outlines.empty());
    REQUIRE(top.temporary_pocket_peak_outlines.size()==1);
    CHECK_FALSE(top.temporary_pocket_outlines_limited);
    CHECK(top.temporary_pocket_peak_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.));
    const auto bottom=scan({&hollow,&hollow,&solid});
    REQUIRE(bottom.evaluated);
    CHECK(bottom.enclosed_components==0);
    CHECK(bottom.exterior_connected_inner_sections==2);
    CHECK(bottom.temporary_pocket_sections==0);
    CHECK(bottom.temporary_pocket_peak_layer==0);
    CHECK(bottom.temporary_pocket_peak_outlines.empty());
    const auto vent=scan({&solid,&hollow,&side,&hollow,&solid});
    REQUIRE(vent.evaluated);
    CHECK(vent.enclosed_components==0);
    CHECK(vent.exterior_connected_inner_sections==2);
    CHECK(vent.temporary_pocket_sections==1);
    CHECK(vent.temporary_pocket_layers==1);
    CHECK(vent.temporary_pocket_peak_area_mm2==Catch::Approx(36.));
    const ExPolygons empty;
    const auto gap=scan({&solid,&hollow,&empty,&hollow,&solid});
    REQUIRE(gap.evaluated);
    CHECK(gap.enclosed_components==0);
    CHECK(gap.exterior_connected_inner_sections==2);
    CHECK(gap.temporary_pocket_sections==1);
    CHECK(gap.temporary_pocket_layers==1);

    ExPolygon two=outer;
    auto h1=rect(1,1,3,3).contour, h2=rect(6,6,2,2).contour;
    h1.reverse(); h2.reverse();
    two.holes={h1,h2};
    const ExPolygons split{two};
    const auto multiple=scan({&solid,&split,&solid});
    REQUIRE(multiple.evaluated);
    CHECK(multiple.enclosed_components==2);
    CHECK(multiple.enclosed_volume_mm3==Catch::Approx(13.));
    REQUIRE(multiple.findings.size()==2);
    CHECK(multiple.findings.front().volume_mm3==Catch::Approx(9.));
    const std::vector<SLACavityLayerView> cavity_layers{{&solid,.5,1.},{&split,1.5,1.},{&solid,2.5,1.}};
    const auto selected=analyze_sla_cavities(cavity_layers,500000,false,0,0.,2,2);
    REQUIRE(selected.evaluated);REQUIRE(selected.selected_cavity_valid);CHECK(selected.selected_cavity==2);
    CHECK(selected.selected_cavity_layer==2);CHECK(selected.selected_cavity_peak_layer==2);CHECK(selected.selected_cavity_area_mm2==Catch::Approx(4.));
    CHECK(selected.selected_cavity_peak_area_mm2==Catch::Approx(4.));CHECK(selected.selected_cavity_layers==1);
    REQUIRE(selected.selected_cavity_outlines.size()==1);CHECK(selected.selected_cavity_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(4.));
    REQUIRE(selected.selected_cavity_wall_path.evaluated);REQUIRE(selected.selected_cavity_wall_path.valid);
    CHECK(selected.selected_cavity_wall_path.material_length_mm==Catch::Approx(2.).margin(1e-5));
    CHECK((selected.selected_cavity_wall_path.exterior_boundary-selected.selected_cavity_wall_path.cavity_boundary).norm()==Catch::Approx(2.).margin(1e-5));

    REQUIRE(selected.selected_cavity_area_by_layer.size()==3);CHECK(selected.selected_cavity_area_by_layer[0]==0.);CHECK(selected.selected_cavity_area_by_layer[1]==Catch::Approx(4.));CHECK(selected.selected_cavity_area_by_layer[2]==0.);
    const auto zero=analyze_sla_cavities(cavity_layers,500000,false,0,0.,2,1);
    CHECK(zero.selected_cavity_valid);CHECK(zero.selected_cavity_layer==1);CHECK(zero.selected_cavity_area_mm2==0.);CHECK(zero.selected_cavity_outlines.empty());
    // A second enclosed void may be closer than the exterior. Its edge
    // must not be accepted as an external drainage target.
    ExPolygon close_voids=outer;auto first_hole=rect(1,1,3,3).contour,second_hole=rect(4.5,1,2.5,3).contour;first_hole.reverse();second_hole.reverse();close_voids.holes={first_hole,second_hole};
    const ExPolygons close_material{close_voids};const auto exterior_all=diff_ex(rect(-1,-1,12,12),close_material);ExPolygons exterior_only;
    for(const auto& a:exterior_all)if(a.contour.bounding_box().min.x()==scaled(-1.))exterior_only.push_back(a);
    const auto outward=analyze_sla_cavity_wall_path(close_material,{rect(1,1,3,3)},exterior_only);
    REQUIRE(outward.valid);CHECK(outward.material_length_mm==Catch::Approx(1.).margin(1e-5));
    CHECK(outward.material_length_mm>.5);CHECK_FALSE(analyze_sla_cavity_wall_path(close_material,{rect(1,1,3,3)},{}).evaluated);
    const auto path_limit=analyze_sla_cavity_wall_path(close_material,{rect(1,1,3,3)},exterior_only,0);CHECK(path_limit.limited);CHECK_FALSE(path_limit.valid);
    const auto no_comp=analyze_sla_cavities(cavity_layers,500000,false,0,0.,3,0);
    CHECK_FALSE(no_comp.selected_cavity_valid);CHECK(no_comp.selected_cavity_outlines.empty());
    const auto no_layer=analyze_sla_cavities(cavity_layers,500000,false,0,0.,1,4);
    CHECK(no_layer.selected_cavity_valid);CHECK(no_layer.selected_cavity_layer==0);CHECK(no_layer.selected_cavity_outlines.empty());

    const auto limited=scan({&solid,&hollow,&solid},1);
    CHECK(limited.limited);
    CHECK_FALSE(limited.evaluated);
    CHECK(limited.enclosed_components==0);
    CHECK(limited.temporary_pocket_sections==0);
    const std::vector<SLACavityLayerView> missing{{&solid,.5,1.},{&hollow,2.5,1.}};
    const auto invalid=analyze_sla_cavities(missing);
    CHECK(invalid.invalid_layers);
    CHECK_FALSE(invalid.evaluated);

    // A real sliced closed shell, not synthetic layer data. Inner cavity
    // normals are reversed so the native material sections contain a void.
    Model model;
    auto* object=model.add_object();
    auto shell=make_cube(10,10,10);
    auto inside=make_cube(6,6,6);
    inside.translate(2.f,2.f,2.f);
    for(auto& f:inside.its.indices) std::swap(f[1],f[2]);
    its_merge(shell.its,inside.its);
    object->add_volume(std::move(shell),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.display_width.value=100.;
    options.display_height.value=80.;
    options.display_pixels_x.value=200;
    options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});
    print.process();
    print.finalize();
    REQUIRE(print.exposure_stack_ready());
    REQUIRE(print.objects().size()==1);
    const auto actual=print.objects().front()->cavity_report(500000,true);
    REQUIRE(actual.evaluated);
    CHECK(actual.checked_layers==actual.layers);
    CHECK(actual.enclosed_components==1);
    CHECK(actual.enclosed_volume_mm3==Catch::Approx(216.).margin(.05));
    REQUIRE(actual.findings.size()==1);
    CHECK(actual.findings.front().sections==12);
    CHECK(actual.outline_sections==1);
    const auto selected_actual=print.objects().front()->cavity_report(500000,false,0,0.,1,0);
    REQUIRE(selected_actual.selected_cavity_valid);CHECK(selected_actual.selected_cavity_layers==12);CHECK(selected_actual.selected_cavity_peak_area_mm2==Catch::Approx(36.).margin(.05));
    REQUIRE(selected_actual.selected_cavity_first_layer>1);CHECK(selected_actual.selected_cavity_last_layer-selected_actual.selected_cavity_first_layer+1==12);REQUIRE(selected_actual.selected_cavity_outlines.size()==1);
    CHECK(selected_actual.selected_cavity_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.).margin(.05));
    const auto actual_last=print.objects().front()->cavity_report(500000,false,0,0.,1,selected_actual.selected_cavity_last_layer);
    CHECK(actual_last.selected_cavity_layer==selected_actual.selected_cavity_last_layer);CHECK(actual_last.selected_cavity_area_mm2==Catch::Approx(36.).margin(.05));
    REQUIRE(actual_last.selected_cavity_wall_path.valid);CHECK(actual_last.selected_cavity_wall_path.material_length_mm==Catch::Approx(2.).margin(.05));
    REQUIRE(actual_last.selected_cavity_wall_ray.evaluated);REQUIRE(actual_last.selected_cavity_wall_ray.valid);CHECK(actual_last.selected_cavity_wall_ray.axis_eligible);
    CHECK(actual_last.selected_cavity_wall_ray.wall_mm==Catch::Approx(2.).margin(.05));
    CHECK(actual_last.selected_cavity_wall_ray.shell_hits==2);CHECK(actual_last.selected_cavity_wall_ray.original_hits==1);
    CHECK(actual_last.selected_cavity_wall_ray.outward_normal.dot(actual_last.selected_cavity_wall_ray.inward_axis)<-.9);
    const size_t middle=(selected_actual.selected_cavity_first_layer+selected_actual.selected_cavity_last_layer)/2;
    const auto actual_bore=print.objects().front()->cavity_report(500000,false,0,0.,1,middle,2.);
    REQUIRE(actual_bore.selected_cavity_bore.evaluated);REQUIRE(actual_bore.selected_cavity_bore.valid);
    CHECK(actual_bore.selected_cavity_bore.rays_expected==49);CHECK(actual_bore.selected_cavity_bore.rays_checked==49);CHECK(actual_bore.selected_cavity_bore.rays_valid==49);
    CHECK(actual_bore.selected_cavity_bore.minimum_wall_mm==Catch::Approx(2.).margin(.05));CHECK(actual_bore.selected_cavity_bore.maximum_wall_mm==Catch::Approx(2.).margin(.05));
    CHECK(actual_bore.selected_cavity_bore.required_depth_mm==Catch::Approx(2.2).margin(.05));CHECK(actual_bore.selected_cavity_bore.outer_extension_mm==Catch::Approx(.2).margin(.05));
    REQUIRE(actual_bore.selected_cavity_bore_solid.valid);CHECK(actual_bore.selected_cavity_bore_solid.outer_cap_clear);CHECK(actual_bore.selected_cavity_bore_solid.inner_cap_clear);CHECK(actual_bore.selected_cavity_bore_solid.inscribed_material_mm3<6.4);CHECK(actual_bore.selected_cavity_bore_solid.inscribed_material_mm3>6.0);CHECK(actual_bore.selected_cavity_bore_solid.circumscribed_material_mm3>6.2);
    REQUIRE(actual_bore.selected_cavity_bore_clearance.evaluated);CHECK(actual_bore.selected_cavity_bore_clearance.clear);CHECK(actual_bore.selected_cavity_bore_clearance.support.status==SLABoreObstacleStatus::Disabled);CHECK(actual_bore.selected_cavity_bore_clearance.pad.status==SLABoreObstacleStatus::Disabled);



    const auto actual_clear=print.objects().front()->cavity_report(500000,false,0,0.,1,1);
    CHECK(actual_clear.selected_cavity_area_mm2==0.);CHECK(actual_clear.selected_cavity_outlines.empty());

    const auto& peak=actual.findings.front();
    CHECK(peak.peak_section.area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.).margin(.05));
    CHECK(peak.peak_z_mm>peak.bottom_z_mm);
    CHECK(peak.peak_z_mm<peak.top_z_mm);
    REQUIRE(actual.volume_components==1);
    REQUIRE_FALSE(actual.volumes_limited);
    REQUIRE(peak.volume_triangles.size()==actual.volume_triangle_count*3);
    double volume=0.;
    for(size_t j=0;j+2<peak.volume_triangles.size();j+=3) {
        const auto& a=peak.volume_triangles[j]; const auto& b=peak.volume_triangles[j+1]; const auto& c=peak.volume_triangles[j+2];
        volume+=a.dot(b.cross(c))/6.;
    }
    CHECK(volume==Catch::Approx(actual.enclosed_volume_mm3).margin(.05));
    CHECK(actual.temporary_pocket_sections==0);

    const size_t chosen_id=object->instances.front()->id().id;
    const auto alone=print.review_bore_plate_obstacles(object->id(),chosen_id,actual_bore.selected_cavity_wall_ray,actual_bore.selected_cavity_bore);
    REQUIRE(alone.evaluated);CHECK(alone.clear);CHECK(alone.other_instances==0);
    CHECK_FALSE(print.review_bore_plate_obstacles(object->id(),0,actual_bore.selected_cavity_wall_ray,actual_bore.selected_cavity_bore).evaluated);
    const auto placement=print.prepare_cavity_bore_placement(object->id(),chosen_id,1,middle,2.,object);
    REQUIRE(placement.valid);CHECK(placement.actual_outer_extension_mm==Catch::Approx(1.).margin(.01));CHECK(placement.inner_depth_mm==Catch::Approx(2.2).margin(.05));CHECK(placement.diameter_mm==Catch::Approx(2.));
    CHECK_FALSE(print.prepare_cavity_bore_placement(object->id(),0,1,middle,2.).valid);
    object->sla_drain_holes.push_back(placement.hole);
    auto process_placement=[&]{print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));print.set_task(PrintBase::TaskParams{});print.process();print.finalize();REQUIRE(print.exposure_stack_ready());};
    process_placement();
    const auto placed_cavity=print.objects().front()->cavity_report();
    REQUIRE(placed_cavity.evaluated);CHECK(placed_cavity.enclosed_components==0);
    const auto drilled_holes=print.objects().front()->transformed_drainhole_points();REQUIRE(drilled_holes.size()==1);
    CHECK(drilled_holes.front().height==Catch::Approx(3.2).margin(.05));CHECK(drilled_holes.front().radius==Catch::Approx(1.));
    const auto placed_review=print.review_cavity_bore_placement(object->id(),chosen_id,placement,object);
    REQUIRE(placed_review.evaluated);CHECK(placed_review.before_components==1);CHECK(placed_review.after_components==0);CHECK(placed_review.before_enclosed_volume_mm3>200.);CHECK(placed_review.after_enclosed_volume_mm3==0.);
    CHECK(placed_review.original_core_mm3>0.);CHECK(placed_review.model_residual_mm3<.05);CHECK(placed_review.support_residual_mm3==0.);
    auto rounded_baseline=placement;for(auto& vertex:rounded_baseline.source_mesh.vertices)vertex.x()+=.0005f;CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,rounded_baseline,object).evaluated);
    auto reordered_baseline=placement;std::swap(reordered_baseline.source_mesh.vertices[0],reordered_baseline.source_mesh.vertices[1]);for(auto& f:reordered_baseline.source_mesh.indices)for(int k=0;k<3;++k){if(f[k]==0)f[k]=1;else if(f[k]==1)f[k]=0;}std::reverse(reordered_baseline.source_mesh.indices.begin(),reordered_baseline.source_mesh.indices.end());CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,reordered_baseline,object).evaluated);
    auto perturbed_baseline=placement;for(size_t i=0;i<perturbed_baseline.source_mesh.vertices.size();++i)perturbed_baseline.source_mesh.vertices[i].x()+=(i%2?.0004f:-.0004f);CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,perturbed_baseline,object).evaluated);
    auto flipped_baseline=placement;for(auto& f:flipped_baseline.source_mesh.indices)std::swap(f[1],f[2]);const auto flipped_review=print.review_cavity_bore_placement(object->id(),chosen_id,flipped_baseline,object);REQUIRE(flipped_review.evaluated);CHECK(flipped_review.source_winding_changes==flipped_baseline.source_mesh.indices.size());
    auto lifted_baseline=placement;lifted_baseline.source_instance_matrix.translation().z()+=10.;const auto lowered_review=print.review_cavity_bore_placement(object->id(),chosen_id,lifted_baseline,object);REQUIRE(lowered_review.evaluated);CHECK(lowered_review.source_bottom_z_delta_mm==Catch::Approx(-10.));
    auto shifted_baseline=placement;shifted_baseline.source_instance_matrix.translation().x()+=.03;CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,shifted_baseline,object).stale);
    auto changed_baseline=placement;changed_baseline.source_mesh.vertices.front().x()+=.03f;CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,changed_baseline,object).stale);
    {
        ScopedSlic3rTemporaryDir temp("entropy_candidate_bore_3mf");
        model.set_backup_path((temp.path()/"native-backup").string());
        DynamicPrintConfig save_config=DynamicPrintConfig::full_print_config();save_config.apply(static_cast<const SLAPrinterConfig&>(options),true);
        save_config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
        const auto transform=object->instances.front()->get_matrix();
        const Vec3d expected_anchor=transform*placement.hole.pos.cast<double>();
        const Vec3d expected_axis=(transform.linear().inverse().transpose()*placement.hole.normal.cast<double>()).normalized();
        const auto check_reloaded=[&](Model& reopened,const DynamicPrintConfig& cfg){
            REQUIRE(reopened.objects.size()==1);auto* saved=reopened.objects.front();REQUIRE(saved->instances.size()==1);REQUIRE(saved->sla_drain_holes.size()==1);
            const auto& h=saved->sla_drain_holes.front();CHECK(h.radius==Catch::Approx(placement.hole.radius));CHECK(h.height==Catch::Approx(placement.hole.height));CHECK(h.end_radius==0.f);
            const auto matrix=saved->instances.front()->get_matrix();CHECK((matrix*h.pos.cast<double>()).isApprox(expected_anchor,1.e-5));
            CHECK((matrix.linear().inverse().transpose()*h.normal.cast<double>()).normalized().dot(expected_axis)>.99999);
            SL1Archive archive2;SLAPrint print2;print2.set_printer(&archive2);print2.apply(reopened,cfg);print2.set_task(PrintBase::TaskParams{});print2.process();print2.finalize();REQUIRE(print2.exposure_stack_ready());
            REQUIRE(print2.objects().size()==1);const auto result=print2.objects().front()->cavity_report();REQUIRE(result.evaluated);CHECK(result.enclosed_components==0);
            const auto holes=print2.objects().front()->transformed_drainhole_points();REQUIRE(holes.size()==1);CHECK(holes.front().height==Catch::Approx(3.2).margin(.05));
            const auto core=print2.objects().front()->drain_core_report(1,0,true);REQUIRE(core.evaluated);REQUIRE(core.holes.size()==1);CHECK(core.holes.front().original_core_mm3>0.);CHECK(core.holes.front().model_residual_mm3<.05);
        };
        const std::string path=(temp.path()/"native-candidate.3mf").string();
        StoreParams sp;sp.path=path.c_str();sp.model=&model;sp.config=&save_config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
        Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded_cfg;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
        PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
        bool is_bbl=false,is_orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded_cfg,&ctxt,&reopened,&plates,&presets,&is_bbl,&is_orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
        check_reloaded(reopened,loaded_cfg);
        const std::string legacy=(temp.path()/"legacy-candidate.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&save_config,false));
        Model reopened_legacy;DynamicPrintConfig legacy_cfg;ConfigSubstitutionContext legacy_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
        REQUIRE(load_3mf(legacy.c_str(),legacy_cfg,legacy_ctxt,&reopened_legacy,false));check_reloaded(reopened_legacy,legacy_cfg);
    }
    CHECK_FALSE(print.prepare_cavity_bore_placement(object->id(),chosen_id,1,middle,2.).valid);
    object->sla_drain_holes.clear();process_placement();
    CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,placement,object).stale);
    CHECK(print.objects().front()->cavity_report().enclosed_components==1);
    auto* neighbor=object->add_instance();neighbor->set_offset(Vec3d(25.,25.,0.));
    auto* other_plate=object->add_instance();other_plate->set_offset(Vec3d(25.,25.,0.));
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{object->instances.front()->id(),neighbor->id()}));
    auto reprocess=[&]{print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));print.set_task(PrintBase::TaskParams{});print.process();print.finalize();REQUIRE(print.exposure_stack_ready());};
    reprocess();
    const auto duplicate_bore=print.objects().front()->cavity_report(500000,false,0,0.,1,middle,2.);
    REQUIRE(duplicate_bore.selected_cavity_bore.valid);
    const auto collision=print.review_bore_plate_obstacles(object->id(),chosen_id,duplicate_bore.selected_cavity_wall_ray,duplicate_bore.selected_cavity_bore);
    REQUIRE(collision.evaluated);CHECK_FALSE(collision.clear);CHECK(collision.other_instances==1);CHECK(collision.obstructed_components==1);CHECK(collision.unverified_components==0);
    REQUIRE(collision.findings.size()==1);CHECK(collision.findings.front().instance_id==neighbor->id().id);CHECK(collision.findings.front().kind==0);CHECK(collision.findings.front().review.overlap_mm3>0.);
    const auto joint_collision=print.review_shared_cavity_bore(object->id(),chosen_id,1,middle,2.,object);
    REQUIRE(joint_collision.evaluated);CHECK_FALSE(joint_collision.all_clear);CHECK(joint_collision.source_instances==3);CHECK(joint_collision.included_instances==2);CHECK(joint_collision.excluded_instances==1);CHECK(joint_collision.checked_instances==2);CHECK(joint_collision.clear_instances==0);

    neighbor->set_offset(Vec3d(55.,25.,0.));neighbor->set_rotation(Vec3d(0.,0.,PI/2.));
    reprocess();
    const auto moved_bore=print.objects().front()->cavity_report(500000,false,0,0.,1,middle,2.);
    REQUIRE(moved_bore.selected_cavity_bore.valid);
    const auto moved=print.review_bore_plate_obstacles(object->id(),chosen_id,moved_bore.selected_cavity_wall_ray,moved_bore.selected_cavity_bore);
    REQUIRE(moved.evaluated);CHECK(moved.clear);CHECK(moved.other_instances==1);CHECK(moved.separated_components==1);CHECK(moved.findings.empty());
    const auto joint_moved=print.review_shared_cavity_bore(object->id(),chosen_id,1,middle,2.,object);
    REQUIRE(joint_moved.evaluated);CHECK_FALSE(joint_moved.all_clear);CHECK(joint_moved.clear_instances==2);CHECK(joint_moved.excluded_instances==1);
    CHECK_FALSE(print.prepare_cavity_bore_placement(object->id(),chosen_id,1,middle,2.,object).valid);
    other_plate->set_offset(Vec3d(80.,25.,0.));
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{object->instances.front()->id(),neighbor->id(),other_plate->id()}));
    reprocess();const auto joint_complete=print.review_shared_cavity_bore(object->id(),chosen_id,1,middle,2.,object);
    REQUIRE(joint_complete.evaluated);CHECK(joint_complete.all_clear);CHECK(joint_complete.source_instances==3);CHECK(joint_complete.included_instances==3);CHECK(joint_complete.clear_instances==3);
    const auto shared_placement=print.prepare_cavity_bore_placement(object->id(),chosen_id,1,middle,2.,object);
    REQUIRE(shared_placement.valid);CHECK(shared_placement.source_instances.size()==3);
    object->sla_drain_holes.push_back(shared_placement.hole);reprocess();
    REQUIRE(print.objects().size()==1);CHECK(print.objects().front()->instances().size()==3);CHECK(object->sla_drain_holes.size()==1);
    const auto shared_after=print.objects().front()->cavity_report();REQUIRE(shared_after.evaluated);CHECK(shared_after.enclosed_components==0);
    const auto shared_audit=print.review_cavity_bore_placement(object->id(),chosen_id,shared_placement,object);REQUIRE(shared_audit.evaluated);CHECK(shared_audit.affected_instances==3);CHECK(shared_audit.after_components==0);
    object->sla_drain_holes.clear();reprocess();CHECK(print.objects().front()->cavity_report().enclosed_components==1);CHECK(print.review_cavity_bore_placement(object->id(),chosen_id,shared_placement,object).stale);

    // Closed, consistently wound 10x10x10 cup: 6x6 void, open at top,
    // 2mm bottom, no future exterior path until final upper opening.
    indexed_triangle_set cup;
    const auto add_ring=[&](float low,float high,float z) {
        cup.vertices.emplace_back(low,low,z); cup.vertices.emplace_back(high,low,z);
        cup.vertices.emplace_back(high,high,z); cup.vertices.emplace_back(low,high,z);
    };
    add_ring(0,10,0); add_ring(0,10,10); add_ring(2,8,2); add_ring(2,8,10);
    cup.indices.emplace_back(0,2,1); cup.indices.emplace_back(0,3,2);
    cup.indices.emplace_back(8,9,10); cup.indices.emplace_back(8,10,11);
    for (int a=0;a<4;++a) {
        const int b=(a+1)%4;
        cup.indices.emplace_back(a,b,b+4); cup.indices.emplace_back(a,b+4,a+4);
        cup.indices.emplace_back(a+8,b+12,b+8); cup.indices.emplace_back(a+8,a+12,b+12);
        cup.indices.emplace_back(a+4,b+4,b+12); cup.indices.emplace_back(a+4,b+12,a+12);
    }
    Model cup_model;
    auto* cup_obj=cup_model.add_object();
    cup_obj->add_volume(TriangleMesh(cup),ModelVolumeType::MODEL_PART,false);
    cup_obj->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SL1Archive cup_archive;
    SLAPrint cup_print;
    cup_print.set_printer(&cup_archive);
    cup_print.apply(cup_model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    cup_print.set_task(PrintBase::TaskParams{});
    cup_print.process();
    cup_print.finalize();
    REQUIRE(cup_print.exposure_stack_ready());
    REQUIRE(cup_print.objects().size()==1);
    const auto opened=cup_print.objects().front()->cavity_report();
    REQUIRE(opened.evaluated);
    CHECK(opened.enclosed_components==0);
    CHECK(opened.temporary_pocket_sections==16);
    CHECK(opened.temporary_pocket_layers==16);
    CHECK(opened.exterior_connected_inner_sections==16);
    CHECK(opened.temporary_pocket_peak_area_mm2==Catch::Approx(36.).margin(.02));
    CHECK(opened.temporary_pocket_peak_layer==5);
    CHECK(opened.temporary_pocket_peak_z_mm==Catch::Approx(2.25).margin(.01));
    REQUIRE(opened.temporary_pocket_affected_layers.size()==16);
    const auto alternate=cup_print.objects().front()->cavity_report(500000,false,opened.temporary_pocket_affected_layers.back());
    REQUIRE(alternate.evaluated);
    CHECK(alternate.temporary_pocket_selected_layer==20);
    CHECK(alternate.temporary_pocket_selected_z_mm==Catch::Approx(9.75).margin(.01));
    CHECK(alternate.temporary_pocket_selected_area_mm2==Catch::Approx(36.).margin(.02));
    REQUIRE(alternate.temporary_pocket_selected_outlines.size()==1);
    REQUIRE(opened.temporary_pocket_peak_outlines.size()==1);
    CHECK(opened.temporary_pocket_peak_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.).margin(.02));
    const auto wide=cup_print.objects().front()->cavity_report(500000,false,0,20.);
    REQUIRE(wide.evaluated);CHECK(wide.restricted_vent_sections==0);
    const auto restricted=cup_print.objects().front()->cavity_report(500000,false,0,40.);
    REQUIRE(restricted.evaluated);CHECK(restricted.enclosed_components==0);
    CHECK(restricted.restricted_vent_sections==15);CHECK(restricted.restricted_vent_components==15);
    CHECK(restricted.restricted_vent_volume_mm3==Catch::Approx(270.).margin(.2));
    CHECK(restricted.restricted_vent_layers==15);
    CHECK(restricted.restricted_vent_peak_area_mm2==Catch::Approx(36.).margin(.02));
    REQUIRE(restricted.restricted_vent_area_by_layer.size()==restricted.layers);
    CHECK(restricted.restricted_vent_peak_layer>0);
    CHECK(restricted.restricted_vent_area_by_layer[restricted.restricted_vent_peak_layer-1]==Catch::Approx(36.).margin(.02));
    REQUIRE(restricted.restricted_vent_peak_outlines.size()==1);
    CHECK(restricted.restricted_vent_peak_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.).margin(.02));
    CHECK(wide.restricted_vent_layers==0);CHECK(wide.restricted_vent_peak_layer==0);
    CHECK(restricted.temporary_pocket_sections==opened.temporary_pocket_sections);
}

TEST_CASE("SLA enclosed cavity peak outlines preserve islands and display limits", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    auto outer=rect(0,0,10,10),ring=outer;
    auto void_ring=rect(2,2,6,6).contour; void_ring.reverse(); ring.holes.push_back(void_ring);
    // A solid island inside the void makes its box centre invalid as a risk point.
    const ExPolygons solid{outer},hollow{ring,rect(4,4,2,2)};
    const std::vector<SLACavityLayerView> layers{{&solid,.5,1.},{&hollow,1.5,1.},{&solid,2.5,1.}};
    const auto report=analyze_sla_cavities(layers);
    REQUIRE(report.evaluated);
    REQUIRE(report.findings.size()==1);
    REQUIRE(report.outline_sections==1);
    const auto& peak=report.findings.front().peak_section;
    CHECK(peak.area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(32.));
    REQUIRE(peak.holes.size()==1);
    CHECK_FALSE(peak.contains(Point(scaled(5.),scaled(5.)),false));
    CHECK(peak.contains(Point(scaled(3.),scaled(3.)),false));
    const auto open=analyze_sla_cavities({{&solid,.5,1.},{&hollow,1.5,1.}});
    REQUIRE(open.evaluated);
    CHECK(open.enclosed_components==0);
    CHECK(open.temporary_pocket_peak_area_mm2==Catch::Approx(32.));
    REQUIRE(open.temporary_pocket_peak_outlines.size()==1);
    const auto& open_peak=open.temporary_pocket_peak_outlines.front();
    REQUIRE(open_peak.holes.size()==1);
    CHECK_FALSE(open_peak.contains(Point(scaled(5.),scaled(5.)),false));
    CHECK(open_peak.contains(Point(scaled(3.),scaled(3.)),false));
    // Open cavity with a real 1 mm² contiguous opening at its neck.
    ExPolygon narrow_ring=outer;auto narrow_hole=rect(4.5,4.5,1,1).contour;
    narrow_hole.reverse();narrow_ring.holes.push_back(narrow_hole);
    const ExPolygons wide_void{ring},narrow_void{narrow_ring};
    const std::vector<SLACavityLayerView> neck{{&solid,.5,1.},{&wide_void,1.5,1.},{&narrow_void,2.5,1.},{&narrow_void,3.5,1.}};
    const auto narrow=analyze_sla_cavities(neck,500000,false,0,2.);
    REQUIRE(narrow.evaluated);CHECK(narrow.enclosed_components==0);CHECK(narrow.restricted_vent_sections==2);
    CHECK(narrow.restricted_vent_components==2);CHECK(narrow.restricted_vent_volume_mm3==Catch::Approx(37.));
    REQUIRE(narrow.restricted_vent_area_by_layer.size()==4);
    CHECK(narrow.restricted_vent_area_by_layer[0]==0.);
    CHECK(narrow.restricted_vent_area_by_layer[1]==Catch::Approx(36.));
    CHECK(narrow.restricted_vent_area_by_layer[2]==Catch::Approx(1.));
    CHECK(narrow.restricted_vent_area_by_layer[3]==0.);
    CHECK(narrow.restricted_vent_layers==2);CHECK(narrow.restricted_vent_peak_layer==2);
    CHECK(narrow.restricted_vent_peak_z_mm==Catch::Approx(1.5));CHECK(narrow.restricted_vent_peak_area_mm2==Catch::Approx(36.));
    REQUIRE(narrow.restricted_vent_peak_outlines.size()==1);
    CHECK(narrow.restricted_vent_peak_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(36.));
    const auto selected_neck=analyze_sla_cavities(neck,500000,false,3,2.);
    REQUIRE(selected_neck.restricted_vent_selected_outlines.size()==1);
    CHECK(selected_neck.restricted_vent_selected_layer==3);CHECK(selected_neck.restricted_vent_selected_z_mm==Catch::Approx(2.5));
    CHECK(selected_neck.restricted_vent_selected_area_mm2==Catch::Approx(1.));
    CHECK(selected_neck.restricted_vent_selected_outlines.front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(1.));
    const auto safe_neck=analyze_sla_cavities(neck,500000,false,4,2.);
    CHECK(safe_neck.restricted_vent_selected_layer==4);CHECK(safe_neck.restricted_vent_selected_area_mm2==0.);CHECK(safe_neck.restricted_vent_selected_outlines.empty());
    const auto invalid_neck=analyze_sla_cavities(neck,500000,false,5,2.);
    CHECK(invalid_neck.restricted_vent_selected_layer==0);CHECK(invalid_neck.restricted_vent_selected_outlines.empty());
    CHECK(open.restricted_vent_area_by_layer.empty());
    const auto allowed=analyze_sla_cavities(neck,500000,false,0,1.);
    REQUIRE(allowed.evaluated);CHECK(allowed.restricted_vent_sections==0);CHECK(allowed.restricted_vent_volume_mm3==0.);
    REQUIRE(allowed.restricted_vent_area_by_layer.size()==4);
    CHECK(std::all_of(allowed.restricted_vent_area_by_layer.begin(),allowed.restricted_vent_area_by_layer.end(),[](double area){return area==0.;}));
    CHECK(allowed.restricted_vent_peak_layer==0);
    CHECK(analyze_sla_cavities(neck,500000,false,0,-1.).invalid_layers);
    // 101 disconnected voids: classify all, show whole contours for the largest 100.
    ExPolygon board=rect(0,0,40,40),perforated=board;
    for (size_t i=0;i<101;++i) {
        auto hole=rect(1.+3.*double(i%12),1.+3.*double(i/12),1.,1.).contour;
        hole.reverse(); perforated.holes.push_back(std::move(hole));
    }
    const ExPolygons full{board},many{perforated};
    const auto bounded=analyze_sla_cavities({{&full,.5,1.},{&many,1.5,1.},{&full,2.5,1.}});
    REQUIRE(bounded.evaluated);
    CHECK(bounded.enclosed_components==101);
    const auto open_many=analyze_sla_cavities({{&full,.5,1.},{&many,1.5,1.}});
    REQUIRE(open_many.evaluated);
    CHECK(open_many.temporary_pocket_sections==101);
    CHECK(open_many.temporary_pocket_layers==1);
    CHECK(open_many.temporary_pocket_peak_area_mm2==Catch::Approx(101.));
    CHECK(open_many.temporary_pocket_outlines_limited);
    CHECK(open_many.temporary_pocket_peak_outlines.empty());
    const auto small_open_many=analyze_sla_cavities({{&full,.5,1.},{&many,1.5,1.},{&many,2.5,1.}},500000,false,2,2.);
    REQUIRE(small_open_many.evaluated);CHECK(small_open_many.restricted_vent_sections==101);
    CHECK(small_open_many.restricted_vent_peak_area_mm2==Catch::Approx(101.));
    CHECK(small_open_many.restricted_vent_peak_limited);CHECK(small_open_many.restricted_vent_peak_outlines.empty());
    CHECK(small_open_many.restricted_vent_selected_limited);CHECK(small_open_many.restricted_vent_selected_outlines.empty());
    CHECK(bounded.outlines_limited);
    REQUIRE(bounded.outline_sections==100);
    REQUIRE(bounded.findings.size()==100);
    for (const auto& f:bounded.findings) {
        CHECK(f.peak_section.contour.points.size()==4);
        CHECK(f.peak_section.area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(1.));
    }
}


TEST_CASE("SLA angled drain placement preserves physical axis and opens the full entry cross section", "[Model][SLA]")
{
    Transform3d transform=Transform3d::Identity();
    transform.linear()=Eigen::AngleAxisd(.4,Vec3d::UnitY()).toRotationMatrix()*Vec3d(2.,.75,1.3).asDiagonal();
    const Vec3d local(10.,10.,0.);
    const Vec3d outward=(transform.linear().inverse().transpose()*Vec3d(0,0,-1)).normalized();
    const auto angled=sla::drain_hole_from_surface(transform,transform*local,outward,4.,8.,45.,90.);
    REQUIRE(angled.has_value());
    const Vec3d world_axis=(transform.linear().inverse().transpose()*angled->normal.cast<double>()).normalized();
    CHECK(world_axis.dot(-outward)==Catch::Approx(std::sqrt(.5)).margin(1e-6));
    CHECK(angled->pos.cast<double>().isApprox(local,1e-5));
    CHECK_FALSE(sla::drain_hole_from_surface(transform,transform*local,outward,4.,8.,61.,0.));
    CHECK_FALSE(sla::drain_hole_from_surface(transform,transform*local,outward,4.,8.,45.,361.));

    Model model;
    auto* object=model.add_object();
    object->add_volume(make_cube(20,20,20),ModelVolumeType::MODEL_PART,false);
    object->add_instance();
    const auto hole=sla::drain_hole_from_surface(Transform3d::Identity(),local,Vec3d(0,0,-1),4.,8.,45.,0.);
    REQUIRE(hole.has_value());
    object->sla_drain_holes.push_back(*hole);
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    SLAPrint print;
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    PrintBase::TaskParams task; task.to_object_step=slaposSliceSupports;
    print.set_task(task); print.process(); print.finalize();
    REQUIRE(print.objects().size()==1);
    const auto* printed=print.objects().front();
    REQUIRE(printed->is_step_done(slaposObjectSlice));
    const auto holes=printed->transformed_drainhole_points();
    REQUIRE(holes.size()==1);
    const auto& transformed=holes.front();
    REQUIRE(transformed.height==Catch::Approx(11.).margin(1e-4));
    const Vec3d axis=transformed.normal.cast<double>();
    const Vec3d pos=transformed.pos.cast<double>();
    const Vec3d anchor=printed->trafo()*hole->pos.cast<double>();
    CHECK((pos+3.*axis).isApprox(anchor,1e-5));
    CHECK((pos+double(transformed.height)*axis).isApprox(anchor+8.*axis,1e-5));
    size_t checked=0;
    for (const auto& rec:printed->get_slice_index()) {
        const double z=rec.slice_level();
        const double relative=z-anchor.z();
        if (relative<0.2 || relative>4.) continue;
        const auto& section=rec.get_slice(soModel);
        REQUIRE(section.size()==1);
        REQUIRE(section.front().holes.size()==1);
        const auto& opening=section.front().holes.front();
        const Point center=opening.bounding_box().center();
        const Vec3d expected=pos+((z-pos.z())/axis.z())*axis;
        CHECK(unscaled<double>(center.x())==Catch::Approx(expected.x()).margin(.15));
        CHECK(unscaled<double>(center.y())==Catch::Approx(expected.y()).margin(.15));
        const double area=std::abs(opening.area())*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(area==Catch::Approx(PI*4./std::sqrt(.5)).margin(.25));
        ++checked;
    }
    CHECK(checked>=6);
}

TEST_CASE("SLA existing drain holes can be reoriented atomically on the original physical surface", "[Model][SLA]")
{
    const auto mesh=make_cube(20,20,20);
    Transform3d scene=Transform3d::Identity();
    scene.linear()=Eigen::AngleAxisd(.31,Vec3d::UnitY()).toRotationMatrix()*Vec3d(-1.4,.8,1.2).asDiagonal();
    scene.translation()=Vec3d(32.,4.,7.);
    const Vec3d a(8.,6.,0.), b(0.,8.,11.);
    const Vec3d out_a=(scene.linear().inverse().transpose()*Vec3d(0,0,-1)).normalized();
    const Vec3d out_b=(scene.linear().inverse().transpose()*Vec3d(-1,0,0)).normalized();
    auto first=sla::drain_hole_from_surface(scene,scene*a,out_a,4.,8.,25.,90.);
    auto second=sla::drain_hole_from_surface(scene,scene*b,out_b,3.,7.,10.,0.);
    REQUIRE(first.has_value());
    REQUIRE(second.has_value());
    sla::DrainHoles holes{*first,*second,sla::DrainHole(Vec3f(10,10,10),Vec3f::UnitZ(),1.f,4.f)};
    auto updated=sla::reorient_drain_holes(mesh,scene,holes,{true,true,false},45.,120.);
    REQUIRE(updated.has_value());
    REQUIRE(updated->size()==holes.size());
    for (size_t i=0;i<2;++i) {
        CHECK((*updated)[i].pos==holes[i].pos);
        CHECK((*updated)[i].radius==holes[i].radius);
        CHECK((*updated)[i].height==holes[i].height);
        const Vec3d axis=(scene.linear().inverse().transpose()*(*updated)[i].normal.cast<double>()).normalized();
        const Vec3d inward=-(i==0?out_a:out_b);
        CHECK(axis.dot(inward)==Catch::Approx(std::sqrt(.5)).margin(1e-5));
        auto expected=sla::drain_hole_from_surface(scene,scene*(i==0?a:b),-inward,
            holes[i].radius*2.,holes[i].height,45.,120.);
        REQUIRE(expected.has_value());
        CHECK((*updated)[i].normal.isApprox(expected->normal,1e-5f));
    }
    CHECK((*updated)[2]==holes[2]);
    CHECK_FALSE(sla::reorient_drain_holes(mesh,scene,holes,{true,false,true},45.,0.));
    CHECK_FALSE(sla::reorient_drain_holes(mesh,scene,holes,{false,false,false},45.,0.));
    CHECK_FALSE(sla::reorient_drain_holes(mesh,scene,holes,{true},45.,0.));
    CHECK_FALSE(sla::reorient_drain_holes(mesh,scene,holes,{true,false,false},61.,0.));
    CHECK_FALSE(sla::reorient_drain_holes(mesh,scene,holes,{true,false,false},45.,361.));
    auto one=sla::reorient_drain_holes(mesh,scene,holes,{false,true,false},0.,0.);
    REQUIRE(one.has_value());
    CHECK(one->front()==holes.front());
    const Vec3d axis=(scene.linear().inverse().transpose()*(*one)[1].normal.cast<double>()).normalized();
    CHECK(axis.dot(-out_b)==Catch::Approx(1.).margin(1e-6));

    // A changed stored axis must reach the native slice geometry rather
    // than being just a UI/metadata change.
    const Vec3d base(10.,10.,0.);
    auto initial=sla::drain_hole_from_surface(Transform3d::Identity(),base,Vec3d(0,0,-1),4.,8.,30.,0.);
    REQUIRE(initial.has_value());
    auto normal=sla::reorient_drain_holes(mesh,Transform3d::Identity(),{*initial},{true},0.,0.);
    REQUIRE(normal.has_value());
    Model model;
    auto* object=model.add_object();
    object->add_volume(TriangleMesh(mesh),ModelVolumeType::MODEL_PART,false);
    object->add_instance();
    object->sla_drain_holes=*normal;
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    SLAPrint print;
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    PrintBase::TaskParams task; task.to_object_step=slaposSliceSupports;
    print.set_task(task); print.process(); print.finalize();
    REQUIRE(print.objects().size()==1);
    const auto* printed=print.objects().front();
    REQUIRE(printed->is_step_done(slaposObjectSlice));
    const auto cutters=printed->transformed_drainhole_points();
    REQUIRE(cutters.size()==1);
    CHECK(cutters.front().height==Catch::Approx(9.).margin(1e-5));
    const Vec3d anchor=printed->trafo()*base;
    size_t checked=0;
    for (const auto& rec:printed->get_slice_index()) {
        const double relative=rec.slice_level()-anchor.z();
        if (relative<.2 || relative>4.) continue;
        const auto& section=rec.get_slice(soModel);
        REQUIRE(section.size()==1);
        REQUIRE(section.front().holes.size()==1);
        const auto& opening=section.front().holes.front();
        const Point center=opening.bounding_box().center();
        CHECK(unscaled<double>(center.x())==Catch::Approx(anchor.x()).margin(.1));
        CHECK(unscaled<double>(center.y())==Catch::Approx(anchor.y()).margin(.1));
        CHECK(std::abs(opening.area())*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*4.).margin(.25));
        ++checked;
    }
    CHECK(checked>=6);
}

TEST_CASE("SLA auto through-hole verifies actual crossings and clears the full far bore", "[Model][SLA]")
{
    const Transform3d identity=Transform3d::Identity();
    const Vec3d base(10.,10.,0.), outward(0,0,-1);
    const auto cube=make_cube(20,20,20);
    auto straight=sla::through_drain_hole_from_surface(cube,identity,base,outward,4.);
    REQUIRE(straight.has_value());
    CHECK(straight->height==Catch::Approx(21.).margin(1e-5));
    CHECK(straight->pos.cast<double>().isApprox(base,1e-6));
    CHECK(straight->normal.isApprox(Vec3f::UnitZ(),1e-6f));

    // Do not size the hole to unrelated distant parts of the same object.
    auto distant=cube;
    auto tall=make_cube(20,20,120);
    tall.translate(50.f,0.f,0.f);
    distant.merge(tall);
    auto near=sla::through_drain_hole_from_surface(distant,identity,base,outward,4.);
    REQUIRE(near.has_value());
    CHECK(near->height==Catch::Approx(21.).margin(1e-5));
    auto multiple=cube;
    auto upper=make_cube(20,20,10);
    upper.translate(0.f,0.f,30.f);
    multiple.merge(upper);
    auto multi=sla::through_drain_hole_from_surface(multiple,identity,base,outward,4.);
    REQUIRE(multi.has_value());
    CHECK(multi->height==Catch::Approx(41.).margin(1e-5));

    CHECK_FALSE(sla::through_drain_hole_from_surface(cube,identity,Vec3d(10,10,5),outward,4.));
    CHECK_FALSE(sla::through_drain_hole_from_surface(cube,identity,base,-outward,4.));
    CHECK_FALSE(sla::through_drain_hole_from_surface(make_cube(20,20,120),identity,base,outward,4.));
    auto open=cube;
    open.its.indices.erase(std::remove_if(open.its.indices.begin(),open.its.indices.end(),[&](const Vec3i32& f) {
        return open.its.vertices[f[0]].z()>19.99f && open.its.vertices[f[1]].z()>19.99f && open.its.vertices[f[2]].z()>19.99f;
    }),open.its.indices.end());
    CHECK_FALSE(sla::through_drain_hole_from_surface(open,identity,base,outward,4.));

    Transform3d scaled=Transform3d::Identity();
    scaled.linear()=Vec3d(-1.2,.8,1.5).asDiagonal();
    scaled.translation()=Vec3d(6.,9.,3.);
    auto mirrored=sla::through_drain_hole_from_surface(cube,scaled,scaled*base,outward,4.);
    REQUIRE(mirrored.has_value());
    CHECK(mirrored->height==Catch::Approx(31.).margin(1e-4));

    // Test the native LCD object-only slices for the actual oblique bore
    // from first to last layer, not only the computed center-ray depth.
    const double angle=20., radians=angle*PI/180.;
    auto tilted=sla::through_drain_hole_from_surface(cube,identity,base,outward,4.,angle,0.);
    REQUIRE(tilted.has_value());
    CHECK(tilted->height>20./std::cos(radians)+.5);
    CHECK(tilted->height<=100.);
    Model model;
    auto* object=model.add_object();
    object->add_volume(TriangleMesh(cube),ModelVolumeType::MODEL_PART,false);
    object->add_instance();
    object->sla_drain_holes.push_back(*tilted);
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    SLAPrint print;
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    PrintBase::TaskParams task; task.to_object_step=slaposSliceSupports;
    print.set_task(task); print.process(); print.finalize();
    REQUIRE(print.objects().size()==1);
    const auto* printed=print.objects().front();
    REQUIRE(printed->is_step_done(slaposObjectSlice));
    const auto holes=printed->transformed_drainhole_points();
    REQUIRE(holes.size()==1);
    const Vec3d pos=holes.front().pos.cast<double>(),axis=holes.front().normal.cast<double>();
    const Vec3d anchor=printed->trafo()*base;
    size_t checked=0;
    bool bottom=false,top=false;
    for (const auto& rec:printed->get_slice_index()) {
        const double z=rec.slice_level(), dz=z-anchor.z();
        if (dz<.1 || dz>19.99) continue;
        const auto& section=rec.get_slice(soModel);
        REQUIRE(section.size()==1);
        REQUIRE(section.front().holes.size()==1);
        const auto& opening=section.front().holes.front();
        const Point center=opening.bounding_box().center();
        const Vec3d expected=pos+((z-pos.z())/axis.z())*axis;
        CHECK(unscaled<double>(center.x())==Catch::Approx(expected.x()).margin(.15));
        CHECK(unscaled<double>(center.y())==Catch::Approx(expected.y()).margin(.15));
        CHECK(std::abs(opening.area())*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*4./std::cos(radians)).margin(.25));
        bottom|=dz<.6;
        top|=dz>19.4;
        ++checked;
    }
    CHECK(checked>=38);
    CHECK(bottom);
    CHECK(top);
}

TEST_CASE("SLA automatic tapered through hole uses conservative far envelope and real tapered layers", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,20);
    const auto pose=Transform3d::Identity();
    const Vec3d base(10,10,0),outward(0,0,-1);
    const auto straight=sla::through_drain_hole_from_surface(cube,pose,base,outward,4.,0.,0.,1.5);
    REQUIRE(straight);
    CHECK(straight->height==Catch::Approx(21.));
    CHECK(straight->radius==Catch::Approx(2.));
    CHECK(straight->end_radius==Catch::Approx(.75));
    auto distant=cube;auto tall=make_cube(20,20,120);tall.translate(50.f,0.f,0.f);distant.merge(tall);
    const auto near=sla::through_drain_hole_from_surface(distant,pose,base,outward,4.,0.,0.,1.5);
    REQUIRE(near);CHECK(near->height==Catch::Approx(21.));
    auto shells=cube;auto upper=make_cube(20,20,10);upper.translate(0.f,0.f,30.f);shells.merge(upper);
    const auto multi=sla::through_drain_hole_from_surface(shells,pose,base,outward,4.,0.,0.,1.5);
    REQUIRE(multi);CHECK(multi->height==Catch::Approx(41.));
    CHECK_FALSE(sla::through_drain_hole_from_surface(cube,pose,base,outward,4.,0.,0.,.4));
    CHECK_FALSE(sla::through_drain_hole_from_surface(cube,pose,base,outward,4.,0.,0.,5.));
    CHECK_FALSE(sla::through_drain_hole_from_surface(make_cube(20,20,120),pose,base,outward,4.,0.,0.,1.5));
    auto open=cube;open.its.indices.erase(std::remove_if(open.its.indices.begin(),open.its.indices.end(),[&](const Vec3i32& f) {
        return open.its.vertices[f[0]].z()>19.99f && open.its.vertices[f[1]].z()>19.99f && open.its.vertices[f[2]].z()>19.99f;
    }),open.its.indices.end());
    CHECK_FALSE(sla::through_drain_hole_from_surface(open,pose,base,outward,4.,0.,0.,1.5));
    Transform3d mirrored=Transform3d::Identity();mirrored.linear()=Vec3d(-1.2,.8,1.5).asDiagonal();
    const auto scaled=sla::through_drain_hole_from_surface(cube,mirrored,mirrored*base,outward,4.,0.,0.,1.5);
    REQUIRE(scaled);CHECK(scaled->height==Catch::Approx(31.).margin(.001));
    const auto cylindrical=sla::through_drain_hole_from_surface(cube,pose,base,outward,4.,15.,0.);
    const auto tapered=sla::through_drain_hole_from_surface(cube,pose,base,outward,4.,15.,0.,1.5);
    REQUIRE(cylindrical);REQUIRE(tapered);REQUIRE(tapered->tapered());
    CHECK(tapered->height==cylindrical->height);
    CHECK(tapered->pos==cylindrical->pos);
    CHECK(tapered->normal.isApprox(cylindrical->normal,1.e-6f));
    CHECK(tapered->height>20./std::cos(15.*PI/180.)+.5);

    Model model;
    auto* object=model.add_object();
    object->add_volume(cube,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->sla_drain_holes={*tapered};
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;
    options.hollowing_enable.value=false;options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
    const auto* po=print.objects().front();const auto cutters=po->transformed_drainhole_points();
    REQUIRE(cutters.size()==1);
    const auto& cutter=cutters.front();
    const Vec3d anchor=po->trafo()*tapered->pos.cast<double>(),axis=cutter.normal.cast<double>();
    const double cos_t=axis.z(),sin_t=std::sqrt(std::max(0.,1.-cos_t*cos_t));
    const double k=double(tapered->radius-tapered->end_radius)/double(tapered->height);
    const double e=(cos_t+double(tapered->radius)*sin_t)/(cos_t-k*sin_t);
    CHECK(cutter.height==Catch::Approx(double(tapered->height)+e).margin(.001));
    CHECK(cutter.radius==Catch::Approx(double(tapered->radius)+k*e).margin(.001));
    CHECK(cutter.end_radius==tapered->end_radius);
    CHECK((cutter.pos.cast<double>()+axis*double(cutter.height)).isApprox(anchor+axis*double(tapered->height),1.e-5));
    const auto rotation=Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(),axis.normalized());
    size_t checked=0;bool bottom=false,top=false;
    for(const auto& record:po->get_slice_index()) {
        const double z=record.slice_level(),dz=z-anchor.z();
        if(dz<.1 || dz>19.99)continue;
        std::vector<Vec3d> ring;
        for(int i=0;i<32;++i) {
            const double phi=2.*PI*i/32.;
            const Vec3d radial=rotation*Vec3d(std::cos(phi),std::sin(phi),0.);
            const Vec3d a=anchor-e*axis+(double(tapered->radius)+k*e)*radial,
                b=anchor+double(tapered->height)*axis+double(tapered->end_radius)*radial;
            const double t=(z-a.z())/(b.z()-a.z());
            REQUIRE(t>=0.);REQUIRE(t<=1.);
            ring.push_back(a+t*(b-a));
        }
        double area=0.;
        for(size_t i=0;i<ring.size();++i){const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];area+=a.x()*b.y()-b.x()*a.y();}
        const auto& section=record.get_slice(soModel);
        REQUIRE(section.size()==1);REQUIRE(section.front().holes.size()==1);
        const double real_area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(real_area==Catch::Approx(std::abs(area)*.5).margin(.18));
        bottom|=dz<.6;top|=dz>19.4;++checked;
    }
    CHECK(checked>=38);CHECK(bottom);CHECK(top);
    CHECK(object->sla_drain_holes.front()==*tapered);
}

TEST_CASE("SLA wall risk markers are bounded actual samples across disjoint thin regions", "[Model][SLA]")
{
    auto slab=make_cube(10,10,.4);
    for (int i=1;i<160;++i) {
        auto part=make_cube(10,10,.4);
        part.translate(float(i*15),0.f,0.f);
        its_merge(slab.its,part.its);
    }
    const auto report=sla::assess_wall_thickness(slab.its,1.);
    REQUIRE(report.evaluated);
    REQUIRE_FALSE(report.limited);
    REQUIRE(report.thin>2000);
    REQUIRE(report.risk_markers.size()==2000);
    CHECK(report.findings.size()==100);
    CHECK(report.risk_markers.front().face<12);
    CHECK(report.risk_markers.back().face>=slab.its.indices.size()-12);
    bool ordered=true,valid=true;
    size_t previous=0;
    for (const auto& mark:report.risk_markers) {
        ordered&=mark.face>=previous; previous=mark.face;
        if (mark.face>=slab.its.indices.size()) {valid=false;continue;}
        const auto& f=slab.its.indices[mark.face];
        const Vec3d a=slab.its.vertices[f[0]].cast<double>(),b=slab.its.vertices[f[1]].cast<double>(),
                    c=slab.its.vertices[f[2]].cast<double>();
        const Vec3d n=(b-a).cross(c-a).normalized();
        valid&=mark.point.allFinite() && std::abs(n.dot(mark.point-a))<1e-5 &&
            std::abs(mark.thickness_mm-.4)<1e-3;
    }
    CHECK(ordered);
    CHECK(valid);
    const auto repeat=sla::assess_wall_thickness(slab.its,1.);
    REQUIRE(repeat.risk_markers.size()==report.risk_markers.size());
    CHECK(std::equal(repeat.risk_markers.begin(),repeat.risk_markers.end(),report.risk_markers.begin(),
        [](const auto& a,const auto& b){return a.face==b.face && a.point==b.point && a.thickness_mm==b.thickness_mm;}));
}


TEST_CASE("SLA drain plug layout uses real physical sizes and closed independent meshes", "[Model][SLA]")
{
    const sla::DrainHoles source{
        sla::DrainHole(Vec3f(0,0,0),Vec3f::UnitZ(),1.f,12.f),
        sla::DrainHole(Vec3f(5,0,0),Vec3f(1,0,0),2.f,2.f),
        sla::DrainHole(Vec3f(8,0,0),Vec3f::UnitZ(),.4f,4.f)};
    const auto layout=sla::make_drain_plug_layout(source,{true,true,false},.15,3.,10.,10.);
    REQUIRE(layout.has_value());
    REQUIRE(layout->entries.size()==2);
    CHECK(layout->entries[0].hole_index==1);
    CHECK(layout->entries[1].hole_index==0);
    CHECK(layout->entries[0].radius_mm==Catch::Approx(2.*std::cos(PI/32.)-.15));
    CHECK(layout->entries[1].radius_mm==Catch::Approx(std::cos(PI/32.)-.15));
    CHECK(layout->entries[0].length_mm==Catch::Approx(2.));
    CHECK(layout->entries[1].length_mm==Catch::Approx(3.));
    CHECK(std::hypot(layout->entries[0].x_mm-layout->entries[1].x_mm,
                     layout->entries[0].y_mm-layout->entries[1].y_mm)>=
          layout->entries[0].radius_mm+layout->entries[1].radius_mm+2.-1e-6);
    REQUIRE(its_num_open_edges(layout->mesh)==0);
    const auto parts=its_split(layout->mesh);
    REQUIRE(parts.size()==2);
    for (size_t i=0;i<parts.size();++i) {
        const auto bounds=bounding_box(parts[i]);
        const auto center=bounds.center();
        const auto found=std::find_if(layout->entries.begin(),layout->entries.end(),[&](const auto& e){
            return std::hypot(e.x_mm-center.x(),e.y_mm-center.y())<1e-4;});
        REQUIRE(found!=layout->entries.end());
        const auto& entry=*found;
        CHECK(bounds.min.z()==Catch::Approx(0.).margin(1e-5));
        CHECK(bounds.size().z()==Catch::Approx(entry.length_mm).margin(1e-5));
        CHECK(bounds.size().x()==Catch::Approx(2.*entry.radius_mm).margin(1e-5));
        CHECK(its_num_open_edges(parts[i])==0);
        const double area=16.*entry.radius_mm*entry.radius_mm*std::sin(2.*PI/32.);
        CHECK(its_volume(parts[i])==Catch::Approx(area*entry.length_mm).margin(1e-4));
    }
    REQUIRE_FALSE(sla::make_drain_plug_layout(source,{true,true,false},.15,3.,3.,3.));
    REQUIRE_FALSE(sla::make_drain_plug_layout(source,{false,false,true},.5,3.,20.,20.));
    REQUIRE_FALSE(sla::make_drain_plug_layout(source,{false,false,false},.15,3.,20.,20.));
    REQUIRE_FALSE(sla::make_drain_plug_layout(source,{true},.15,3.,20.,20.));
    auto failed=source; failed[0].failed=true;
    REQUIRE_FALSE(sla::make_drain_plug_layout(failed,{true,false,false},.15,3.,20.,20.));

    // Real native LCD slicing of generated plugs, not just mesh dimensions.
    Model model;
    auto* object=model.add_object();
    object->add_volume(TriangleMesh(layout->mesh),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;
    options.pad_enable.value=false;
    options.hollowing_enable.value=false;
    options.layer_height.value=.5;
    options.initial_layer_height.value=.5;
    options.display_width.value=100.;
    options.display_height.value=80.;
    options.display_pixels_x.value=200;
    options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;
    options.absolute_correction.value=0.;
    options.elefant_foot_compensation.value=0.;
    SL1Archive archive;
    SLAPrint print;
    print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});
    print.process();
    print.finalize();
    REQUIRE(print.exposure_stack_ready());
    REQUIRE(print.objects().size()==1);
    const auto& slices=print.objects().front()->get_slice_index();
    REQUIRE(slices.size()==6);
    for(size_t i=0;i<slices.size();++i) {
        const auto& section=slices[i].get_slice(soModel);
        REQUIRE(section.size()==(i<4?2:1));
        double expected=0.,actual=0.;
        for(const auto& e:layout->entries) if ((double(i)+.5)*.5<e.length_mm)
            expected+=16.*e.radius_mm*e.radius_mm*std::sin(2.*PI/32.);
        for(const auto& s:section) actual+=s.area()*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(actual==Catch::Approx(expected).margin(.05));
    }
}


TEST_CASE("SLA complete cavity surfaces preserve split merge slabs and interior material islands", "[Model][SLA]")
{
    auto rect=[](double x,double y,double w,double h){
        return ExPolygon{Point(scaled(x),scaled(y)),Point(scaled(x+w),scaled(y)),
            Point(scaled(x+w),scaled(y+h)),Point(scaled(x),scaled(y+h))};
    };
    const auto outer=rect(0,0,10,10);
    auto ring=outer,split=outer;
    auto h=rect(2,2,6,6).contour;h.reverse();ring.holes={h};
    auto left=rect(2,2,2.5,6).contour,right=rect(5.5,2,2.5,6).contour;
    left.reverse();right.reverse();split.holes={left,right};
    const ExPolygons solid{outer},joined{ring},separate{split},island{ring,rect(4,4,2,2)};
    auto scan=[](const std::vector<const ExPolygons*>& sections,bool volume=true) {
        std::vector<SLACavityLayerView> layers;
        for(size_t i=0;i<sections.size();++i) layers.push_back({sections[i],double(i)+.5,1.});
        return analyze_sla_cavities(layers,500000,volume);
    };
    auto signed_volume=[](const Pointf3s& tris){
        double v=0.;
        for(size_t j=0;j+2<tris.size();j+=3)v+=tris[j].dot(tris[j+1].cross(tris[j+2]))/6.;
        return v;
    };
    const auto result=scan({&solid,&joined,&separate,&joined,&solid});
    REQUIRE(result.evaluated);
    REQUIRE(result.enclosed_components==1);
    REQUIRE(result.volume_components==1);
    REQUIRE_FALSE(result.volumes_limited);
    REQUIRE(result.findings.size()==1);
    const auto& tris=result.findings.front().volume_triangles;
    REQUIRE(tris.size()==result.volume_triangle_count*3);
    CHECK(result.enclosed_volume_mm3==Catch::Approx(102.));
    CHECK(signed_volume(tris)==Catch::Approx(102.).margin(.01));
    // Joining to two voids removes only the shared footprint from exposed
    // horizontal caps. The actual intervening 1x6 mm strip remains a face.
    double split_cap=0.;
    for(size_t j=0;j+2<tris.size();j+=3) {
        const auto& a=tris[j];const auto& b=tris[j+1];const auto& c=tris[j+2];
        if(std::abs(a.z()-2.)<1e-6 && std::abs(b.z()-2.)<1e-6 && std::abs(c.z()-2.)<1e-6)
            split_cap+=.5*(b-a).cross(c-a).norm();
    }
    CHECK(split_cap==Catch::Approx(6.).margin(.01));
    const std::vector<SLACavityLayerView> split_layers{{&solid,.5,1.},{&joined,1.5,1.},{&separate,2.5,1.},{&joined,3.5,1.},{&solid,4.5,1.}};
    const auto exact_split=analyze_sla_cavities(split_layers,500000,false,0,0.,1,3);
    REQUIRE(exact_split.selected_cavity_valid);CHECK(exact_split.selected_cavity_area_mm2==Catch::Approx(30.));CHECK(exact_split.selected_cavity_peak_area_mm2==Catch::Approx(36.));CHECK(exact_split.selected_cavity_peak_layer==2);
    REQUIRE(exact_split.selected_cavity_outlines.size()==2);double split_area=0.;for(const auto& poly:exact_split.selected_cavity_outlines)split_area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;CHECK(split_area==Catch::Approx(30.));
    const std::vector<SLACavityLayerView> island_layers{{&solid,.5,1.},{&island,1.5,1.},{&solid,2.5,1.}};
    const auto exact_island=analyze_sla_cavities(island_layers,500000,false,0,0.,1,2);
    REQUIRE(exact_island.selected_cavity_outlines.size()==1);CHECK(exact_island.selected_cavity_outlines.front().holes.size()==1);CHECK(exact_island.selected_cavity_area_mm2==Catch::Approx(32.));

    const auto island_report=scan({&solid,&island,&solid});
    REQUIRE(island_report.volume_components==1);
    CHECK(signed_volume(island_report.findings.front().volume_triangles)==Catch::Approx(32.).margin(.01));
    const auto open=scan({&solid,&joined,&joined});
    REQUIRE(open.evaluated);
    CHECK(open.volume_components==0);
    const auto disabled=scan({&solid,&joined,&solid},false);
    REQUIRE(disabled.evaluated);
    CHECK(disabled.enclosed_components==1);
    CHECK(disabled.volume_components==0);
    CHECK(disabled.findings.front().volume_triangles.empty());
    ExPolygon board=rect(0,0,40,40),perforated=board;
    for(size_t i=0;i<101;++i) {
        auto hole=rect(1.+3.*double(i%12),1.+3.*double(i/12),1.,1.).contour;
        hole.reverse();perforated.holes.push_back(std::move(hole));
    }
    const ExPolygons full{board},many{perforated};
    const auto limited=scan({&full,&many,&full});
    REQUIRE(limited.evaluated);
    CHECK(limited.enclosed_components==101);
    CHECK(limited.volume_components==100);
    CHECK(limited.volumes_limited);
    for(const auto& f:limited.findings) CHECK(signed_volume(f.volume_triangles)==Catch::Approx(1.).margin(.001));
}


TEST_CASE("SLA normal tapered drainage preserves physical frustum and actual slice radii", "[Model][SLA]")
{
    const auto hole=sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,8.,0.,0.,2.);
    REQUIRE(hole.has_value());
    REQUIRE(hole->tapered());
    CHECK(hole->radius==Catch::Approx(3.));
    CHECK(hole->end_radius==Catch::Approx(1.));
    CHECK(sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,8.,20.,0.,2.).has_value());
    CHECK_FALSE(sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,2.,60.,0.,2.).has_value());
    CHECK_FALSE(sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,.5,0.,0.,2.).has_value());
    CHECK_FALSE(sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,8.,0.,0.,8.).has_value());
    sla::DrainHole local(Vec3f::Zero(),Vec3f::UnitZ(),3.f,8.f);
    local.end_radius=1.f;
    auto mesh=local.to_mesh();
    REQUIRE(its_num_open_edges(mesh)==0);
    const double polygon_scale=16.*std::sin(2.*PI/32.);
    CHECK(its_volume(mesh)==Catch::Approx(polygon_scale*8./3.*13.).margin(.001));
    CHECK(local.is_inside(Vec3f(1.9f,0.f,4.f)));
    CHECK_FALSE(local.is_inside(Vec3f(2.1f,0.f,4.f)));
    std::array<std::pair<float,Vec3d>,2> hits;
    REQUIRE(local.get_intersections(Vec3f(-10,0,4),Vec3f::UnitX(),hits));
    CHECK(hits[0].first==Catch::Approx(8.));
    CHECK(hits[1].first==Catch::Approx(12.));
    CHECK(hits[0].second.x()>0.);
    CHECK(hits[0].second.z()<0.);
    REQUIRE(local.get_intersections(Vec3f(0,0,-2),Vec3f::UnitZ(),hits));
    CHECK(hits[0].first==Catch::Approx(2.));
    CHECK(hits[1].first==Catch::Approx(10.));
    const auto pins=sla::make_drain_plug_layout({local},{true},.15,3.,20.,20.);
    REQUIRE(pins.has_value());
    CHECK(pins->entries.front().radius_mm==Catch::Approx(std::cos(PI/32.)-.15));
    const auto cube_mesh=make_cube(20,20,20);
    const auto angled=sla::reorient_drain_holes(cube_mesh,Transform3d::Identity(),{*hole},{true},20.,0.);
    REQUIRE(angled.has_value());CHECK(angled->front().end_radius==hole->end_radius);
    CHECK(angled->front().height==hole->height);CHECK(angled->front().pos==hole->pos);
    auto steep=*hole;steep.height=2.;
    CHECK_FALSE(sla::reorient_drain_holes(cube_mesh,Transform3d::Identity(),{steep},{true},60.,0.).has_value());
    const auto reoriented=sla::reorient_drain_holes(cube_mesh,Transform3d::Identity(),{*hole},{true},0.,0.);
    REQUIRE(reoriented.has_value());
    CHECK(reoriented->front().end_radius==Catch::Approx(1.));

    Model model;
    auto* object=model.add_object();
    object->add_volume(cube_mesh, false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->sla_drain_holes.push_back(*hole);
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false; options.pad_enable.value=false; options.hollowing_enable.value=false;
    options.layer_height.value=.5; options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive; SLAPrint print;print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());
    REQUIRE(print.objects().size()==1);
    const auto* po=print.objects().front();
    const auto cutters=po->transformed_drainhole_points();
    REQUIRE(cutters.size()==1);
    CHECK(cutters.front().radius==Catch::Approx(3.25));
    CHECK(cutters.front().height==Catch::Approx(9.));
    CHECK(cutters.front().end_radius==Catch::Approx(1.));
    const auto anchor=po->trafo()*hole->pos.cast<double>();
    size_t checked=0;
    for(const auto& rec:po->get_slice_index()) {
        const double depth=anchor.z()-rec.slice_level();
        if(depth<.1 || depth>7.9)continue;
        const auto& section=rec.get_slice(soModel);
        REQUIRE(section.size()==1);
        REQUIRE(section.front().holes.size()==1);
        const double r=3.-depth/4.;
        const double area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(area==Catch::Approx(polygon_scale*r*r).margin(.12));
        ++checked;
    }
    CHECK(checked==16);
}


TEST_CASE("SLA support solid classes partition exact native cached triangles", "[Model][SLA]")
{
    auto cube=make_cube(10,10,10);
    const sla::SupportPoints contacts{sla::SupportPoint(Vec3f(3,5,0),.35f,false),sla::SupportPoint(Vec3f(7,5,0),.35f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=12.;cfg.ground_facing_only=true;
    cfg.pillar_connection_mode=sla::PillarConnectionMode::cross;
    const auto tree=sla::SupportTree::create(sla::SupportableMesh(cube.its,contacts,cfg));REQUIRE(tree);
    const auto original=tree->retrieve_mesh(sla::MeshType::Support);REQUIRE_FALSE(original.indices.empty());
    const auto display=tree->support_solid_display();
    REQUIRE(display.evaluated);REQUIRE(display.complete_match);CHECK_FALSE(display.limited);
    CHECK(display.source_faces==original.indices.size());CHECK(display.group_faces==original.indices.size());
    CHECK(display.components[size_t(sla::SupportSolidClass::Head)]==2);
    CHECK(display.components[size_t(sla::SupportSolidClass::Pillar)]>0);
    using Triangle=std::array<float,9>;
    auto triangles=[](const indexed_triangle_set& mesh,std::vector<Triangle>& out){
        for(const auto& f:mesh.indices){Triangle triangle{};for(int k=0;k<3;++k)for(int j=0;j<3;++j)
            triangle[size_t(k*3+j)]=mesh.vertices[size_t(f[k])][j];
            out.push_back(triangle);
        }
    };
    std::vector<Triangle> source_faces,group_faces;triangles(original,source_faces);
    for(const auto& group:display.meshes)triangles(group,group_faces);
    std::sort(source_faces.begin(),source_faces.end());std::sort(group_faces.begin(),group_faces.end());
    CHECK(bool(group_faces==source_faces));
    const auto& actual=tree->retrieve_mesh(sla::MeshType::Support);
    CHECK(actual.vertices==original.vertices);CHECK(actual.indices==original.indices);
    const auto empty=sla::SupportTree::create(sla::SupportableMesh(cube.its,{},cfg));REQUIRE(empty);
    CHECK_FALSE(empty->support_solid_display().complete_match);
}

TEST_CASE("SLA miniature supports verify both model contacts and generate actual native support slices", "[Model][SLA]")
{
    auto lower=make_cube(10,10,2),upper=make_cube(10,10,2);
    upper.translate(0.f,0.f,4.5f);its_merge(lower.its,upper.its);
    const sla::IndexedMesh model(lower.its);
    sla::MiniSupportRequest request;request.upper=Vec3d(5,5,4.5);
    const auto plan=sla::plan_mini_support(model,request,0.);
    REQUIRE(plan);CHECK(plan->gap==Catch::Approx(2.5).margin(.001));
    CHECK(plan->lower.isApprox(Vec3d(5,5,2),1e-5));
    CHECK(plan->segments.front().start.z()==Catch::Approx(1.92));
    CHECK(plan->segments.back().end.z()==Catch::Approx(4.58));
    CHECK(plan->segments[1].start_radius==Catch::Approx(.25));
    auto short_request=request;short_request.max_gap=2.;CHECK_FALSE(sla::plan_mini_support(model,short_request,0.));
    auto wrong=request;wrong.upper=Vec3d(5,5,6.5);CHECK_FALSE(sla::plan_mini_support(model,wrong,0.));
    auto edge=request;edge.upper=Vec3d(.04,5,4.5);CHECK_FALSE(sla::plan_mini_support(model,edge,0.));
    CHECK_FALSE(sla::plan_mini_support(model,request,2.));
    auto obstructed=lower.its;auto obstacle=make_cube(.2,.2,.8);obstacle.translate(5.08f,5.08f,2.5f);its_merge(obstructed,obstacle.its);
    CHECK_FALSE(sla::plan_mini_support(sla::IndexedMesh(obstructed),request,0.));
    const auto candidates=sla::find_mini_support_candidates(model,request,0.,nullptr,2.,64);
    REQUIRE(!candidates.plans.empty());
    for(size_t i=0;i<candidates.plans.size();++i){
        CHECK(candidates.plans[i].gap==Catch::Approx(2.5).margin(.001));
        for(size_t j=0;j<i;++j)CHECK(sla::mini_support_pair_clear(candidates.plans[i],candidates.plans[j],.03));
    }
    const auto encoded=sla::serialize_mini_support_requests({request});REQUIRE_FALSE(encoded.empty());
    std::vector<sla::MiniSupportRequest> saved;REQUIRE(sla::parse_mini_support_requests(encoded,saved));REQUIRE(saved.size()==1);CHECK(saved.front().upper.isApprox(request.upper));
    CHECK_FALSE(sla::parse_mini_support_requests(encoded+" bad",saved));CHECK(saved.empty());
    CHECK(sla::serialize_mini_support_requests({request,request}).empty());
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=0.;cfg.manual_mini_supports={request};
    const auto tree=sla::SupportTree::create(sla::SupportableMesh(lower.its,{},cfg));REQUIRE(tree);
    const auto& actual=tree->retrieve_mesh(sla::MeshType::Support);REQUIRE_FALSE(actual.indices.empty());
    CHECK(std::abs(its_volume(actual))>.3);const auto bb=bounding_box(actual);
    CHECK(bb.min.z()==Catch::Approx(1.92).margin(.01));CHECK(bb.max.z()==Catch::Approx(4.58).margin(.01));
    const auto layers=tree->slice({1.8f,2.1f,3.2f,4.4f,4.7f},0.f);REQUIRE(layers.size()==5);
    CHECK(layers.front().empty());CHECK(layers.back().empty());REQUIRE(layers[2].size()==1);
    CHECK(layers[2].front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*.25*.25).margin(.015));
    auto invalid=cfg;invalid.manual_mini_supports={short_request};CHECK_THROWS(sla::SupportTree::create(sla::SupportableMesh(lower.its,{},invalid)));
    const sla::IndexedMesh existing(actual);CHECK_FALSE(sla::mini_support_clear_of_support_mesh(*plan,existing,.03));

    Model project;auto* object=project.add_object();object->add_volume(lower,false);object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->config.set_key_value("support_manual_mini_links",new ConfigOptionString(encoded));
    object->config.set_key_value("support_pillar_diameter",new ConfigOptionFloat(1.3));
    ScopedSlic3rTemporaryDir temp("entropy_mini_3mf");project.set_backup_path((temp.path()/"native-backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const std::string path=(temp.path()/"mini-native.3mf").string();
    StoreParams sp;sp.path=path.c_str();sp.model=&project;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool is_bbl=false,is_orca=false;Semver version;REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&is_bbl,&is_orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);const auto* native=reopened.objects.front()->config.get().option<ConfigOptionString>("support_manual_mini_links");REQUIRE(native);CHECK(native->value==encoded);
    const std::string old=(temp.path()/"mini-legacy.3mf").string();REQUIRE(store_3mf(old.c_str(),&project,&config,false));
    Model legacy;DynamicPrintConfig legacy_cfg;ConfigSubstitutionContext legacy_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(old.c_str(),legacy_cfg,legacy_ctxt,&legacy,false));REQUIRE(legacy.objects.size()==1);
    const auto* legacy_value=legacy.objects.front()->config.get().option<ConfigOptionString>("support_manual_mini_links");REQUIRE(legacy_value);CHECK(legacy_value->value==encoded);
    CHECK_FALSE(legacy.objects.front()->config.get().has("support_pillar_diameter"));
    auto custom=request;custom.lower_tip_diameter=.25;custom.upper_head_length=.55;custom.lower_head_length=.3;
    const auto custom_encoded=sla::serialize_mini_support_requests({custom});REQUIRE(custom_encoded.rfind("v2 ",0)==0);
    object->config.set_key_value("support_manual_mini_links",new ConfigOptionString(custom_encoded));
    const std::string new_native=(temp.path()/"mini-native-v2.3mf").string();sp.path=new_native.c_str();REQUIRE(store_bbs_3mf(sp));
    Model reopened_v2;reopened_v2.set_backup_path((temp.path()/"loaded-v2-backup").string());DynamicPrintConfig loaded_v2;ConfigSubstitutionContext ctxt_v2{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates_v2;std::vector<Preset*> presets_v2;ScopeGuard cleanup_v2([&]{release_PlateData_list(plates_v2);for(auto* preset:presets_v2)delete preset;});
    bool bbl_v2=false,orca_v2=false;Semver version_v2;
    REQUIRE(load_bbs_3mf(new_native.c_str(),&loaded_v2,&ctxt_v2,&reopened_v2,&plates_v2,&presets_v2,&bbl_v2,&orca_v2,&version_v2,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened_v2.objects.size()==1);const auto* value_v2=reopened_v2.objects.front()->config.get().option<ConfigOptionString>("support_manual_mini_links");
    REQUIRE(value_v2);CHECK(value_v2->value==custom_encoded);
    const std::string old_v2=(temp.path()/"mini-legacy-v2.3mf").string();REQUIRE(store_3mf(old_v2.c_str(),&project,&config,false));
    Model legacy_v2;DynamicPrintConfig cfg_v2;ConfigSubstitutionContext old_ctxt_v2{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(old_v2.c_str(),cfg_v2,old_ctxt_v2,&legacy_v2,false));REQUIRE(legacy_v2.objects.size()==1);
    const auto* old_value_v2=legacy_v2.objects.front()->config.get().option<ConfigOptionString>("support_manual_mini_links");REQUIRE(old_value_v2);CHECK(old_value_v2->value==custom_encoded);
    object->config.set_key_value("support_manual_mini_links",new ConfigOptionString("v1 1 5"));
    const std::string malformed=(temp.path()/"mini-malformed.3mf").string();REQUIRE(store_3mf(malformed.c_str(),&project,&config,false));
    Model rejected;DynamicPrintConfig bad_cfg;ConfigSubstitutionContext bad_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    CHECK_FALSE(load_3mf(malformed.c_str(),bad_cfg,bad_ctxt,&rejected,false));

}

TEST_CASE("SLA miniature supports preserve independent lower contact diameter and exposed head lengths", "[Model][SLA]")
{
    auto lower=make_cube(10,10,2),upper=make_cube(10,10,2);upper.translate(0.f,0.f,4.5f);its_merge(lower.its,upper.its);
    const sla::IndexedMesh model(lower.its);
    sla::MiniSupportRequest ordinary;ordinary.upper=Vec3d(8,8,4.5);
    auto custom=ordinary;custom.upper=Vec3d(4,4,4.5);custom.lower_tip_diameter=.25;custom.upper_head_length=.55;custom.lower_head_length=.3;
    const auto plan=sla::plan_mini_support(model,custom,0.);REQUIRE(plan);
    CHECK(plan->segments.front().start_radius==Catch::Approx(.125));CHECK(plan->segments.back().end_radius==Catch::Approx(.175));
    CHECK(plan->segments.front().end.z()-plan->lower.z()==Catch::Approx(.3));
    CHECK(plan->upper.z()-plan->segments.back().start.z()==Catch::Approx(.55));
    CHECK(plan->segments[1].end.z()-plan->segments[1].start.z()==Catch::Approx(1.66));
    auto no_shaft=custom;no_shaft.upper_head_length=2.3;CHECK_FALSE(sla::plan_mini_support(model,no_shaft,0.));
    auto too_wide=custom;too_wide.lower_tip_diameter=.51;CHECK_FALSE(sla::valid_mini_support_request(too_wide));
    auto too_short=custom;too_short.lower_head_length=.01;CHECK_FALSE(sla::valid_mini_support_request(too_short));
    const auto old=sla::serialize_mini_support_requests({ordinary});REQUIRE(old.rfind("v1 ",0)==0);
    std::vector<sla::MiniSupportRequest> parsed;REQUIRE(sla::parse_mini_support_requests(old,parsed));REQUIRE(parsed.size()==1);
    CHECK(parsed[0].lower_tip_diameter==0.);CHECK(parsed[0].upper_head_length==0.);CHECK(parsed[0].lower_head_length==0.);
    const auto mixed=sla::serialize_mini_support_requests({ordinary,custom});REQUIRE(mixed.rfind("v2 ",0)==0);
    REQUIRE(sla::parse_mini_support_requests(mixed,parsed));REQUIRE(parsed.size()==2);
    CHECK(parsed[0].lower_tip_diameter==0.);CHECK(parsed[1].lower_tip_diameter==Catch::Approx(.25));
    CHECK(parsed[1].upper_head_length==Catch::Approx(.55));CHECK(parsed[1].lower_head_length==Catch::Approx(.3));
    CHECK(sla::serialize_mini_support_requests(parsed)==mixed);
    CHECK_FALSE(sla::parse_mini_support_requests(mixed.substr(0,mixed.find_last_of(' ')),parsed));CHECK(parsed.empty());
    CHECK_FALSE(sla::parse_mini_support_requests(mixed+" 0",parsed));CHECK(parsed.empty());
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=0.;cfg.manual_mini_supports={custom};
    const auto tree=sla::SupportTree::create(sla::SupportableMesh(lower.its,{},cfg));REQUIRE(tree);
    REQUIRE_FALSE(tree->retrieve_mesh(sla::MeshType::Support).indices.empty());
    const auto layers=tree->slice({2.1f,3.2f,4.4f},0.f);REQUIRE(layers.size()==3);
    for(const auto& layer:layers)REQUIRE(layer.size()==1);
    const double lower_radius=.125+(.25-.125)*.18/.38;
    const double upper_radius=.25+(.175-.25)*.45/.63;
    CHECK(layers[0].front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*lower_radius*lower_radius).margin(.015));
    CHECK(layers[1].front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*.25*.25).margin(.015));
    CHECK(layers[2].front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*upper_radius*upper_radius).margin(.015));
}

TEST_CASE("SLA saved miniature edits review the actual ordinary support base without subtracting the existing column", "[Model][SLA]")
{
    auto lower=make_cube(10,10,2),upper=make_cube(10,10,2);upper.translate(0.f,0.f,4.5f);its_merge(lower.its,upper.its);
    // A genuine original bed contact on the horizontal lower slab.
    const sla::SupportPoints contacts={sla::SupportPoint(Vec3f(1,1,0),.2f,false)};
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=5.;cfg.ground_facing_only=true;
    const auto original=sla::SupportTree::create(sla::SupportableMesh(lower.its,contacts,cfg));REQUIRE(original);
    const auto& ordinary=original->retrieve_mesh(sla::MeshType::Support);REQUIRE_FALSE(ordinary.indices.empty());
    CHECK(original->miniature_base_mesh()==nullptr);
    sla::MiniSupportRequest first;first.upper=Vec3d(4,4,4.5);first.lower_tip_diameter=.25;first.upper_head_length=.55;first.lower_head_length=.3;
    auto second=first;second.upper=Vec3d(8,8,4.5);
    cfg.manual_mini_supports={first,second};
    const auto both=sla::SupportTree::create(sla::SupportableMesh(lower.its,contacts,cfg));REQUIRE(both);
    const auto* base=both->miniature_base_mesh();REQUIRE(base);REQUIRE_FALSE(base->indices.empty());
    CHECK(base->indices.size()==ordinary.indices.size());CHECK(std::abs(its_volume(*base))==Catch::Approx(std::abs(its_volume(ordinary))).margin(.001));
    const auto& final=both->retrieve_mesh(sla::MeshType::Support);
    REQUIRE(final.indices.size()>base->indices.size());
    auto edited=first;edited.lower_tip_diameter=.3;edited.upper_head_length=.65;edited.lower_head_length=.35;
    const sla::IndexedMesh source(lower.its),actual_base(*base),old_full(final);
    const auto plan=sla::plan_mini_support(source,edited,-5.);REQUIRE(plan);
    CHECK(sla::mini_support_clear_of_support_mesh(*plan,actual_base,.03));
    CHECK_FALSE(sla::mini_support_clear_of_support_mesh(*plan,old_full,.03));
    const auto other=sla::plan_mini_support(source,second,-5.);REQUIRE(other);CHECK(sla::mini_support_pair_clear(*plan,*other,.03));
    cfg.manual_mini_supports={edited,second};
    const auto changed=sla::SupportTree::create(sla::SupportableMesh(lower.its,contacts,cfg));REQUIRE(changed);REQUIRE(changed->miniature_base_mesh());
    CHECK(std::abs(its_volume(*changed->miniature_base_mesh()))==Catch::Approx(std::abs(its_volume(*base))).margin(.001));
    CHECK(std::abs(its_volume(changed->retrieve_mesh(sla::MeshType::Support)))>std::abs(its_volume(*base)));
    cfg.manual_mini_supports={second};
    const auto removed=sla::SupportTree::create(sla::SupportableMesh(lower.its,contacts,cfg));REQUIRE(removed);REQUIRE(removed->miniature_base_mesh());
    CHECK(std::abs(its_volume(removed->retrieve_mesh(sla::MeshType::Support)))<std::abs(its_volume(changed->retrieve_mesh(sla::MeshType::Support))));
    CHECK(std::abs(its_volume(*removed->miniature_base_mesh()))==Catch::Approx(std::abs(its_volume(*base))).margin(.001));
}

TEST_CASE("SLA cross-instance miniature candidate review verifies actual opposing owners and plate obstacles", "[Model][SLA]")
{
    auto lower=make_cube(10,10,2),upper=make_cube(10,10,2);upper.translate(0.f,0.f,4.5f);
    const indexed_triangle_set empty;
    sla::MiniSupportRequest request;
    std::vector<sla::CrossMiniInstanceView> instances={{17,&upper.its,&empty,&empty},{28,&lower.its,&empty,&empty}};
    const auto result=sla::find_cross_instance_mini_candidates(instances,0,request,2.,64);
    REQUIRE(result.evaluated);REQUIRE_FALSE(result.candidates.empty());
    for(const auto& c:result.candidates){
        CHECK(c.upper_instance==17);CHECK(c.lower_instance==28);CHECK(c.plan.gap==Catch::Approx(2.5).margin(.001));
        CHECK(c.plan.upper.z()==Catch::Approx(4.5).margin(.001));CHECK(c.plan.lower.z()==Catch::Approx(2.).margin(.001));
        CHECK(c.plan.upper_face<upper.its.indices.size());CHECK(c.plan.lower_face>=upper.its.indices.size());
    }
    const auto reverse=sla::find_cross_instance_mini_candidates(instances,1,request,2.,64);CHECK(reverse.evaluated);CHECK(reverse.candidates.empty());
    // Real coincident lower owners are ambiguous and must not be chosen.
    instances.push_back({39,&lower.its,&empty,&empty});
    const auto ambiguous=sla::find_cross_instance_mini_candidates(instances,0,request,2.,64);CHECK(ambiguous.evaluated);CHECK(ambiguous.candidates.empty());instances.pop_back();
    // A real support/pad obstacle spanning the local gap blocks all candidates.
    auto blocked=make_cube(10,10,.5);blocked.translate(0.f,0.f,3.f);
    instances[1].supports=&blocked.its;
    const auto obstructed=sla::find_cross_instance_mini_candidates(instances,0,request,2.,64);CHECK(obstructed.evaluated);CHECK(obstructed.candidates.empty());
    instances[1].supports=&empty;instances[1].pad=&blocked.its;
    CHECK(sla::find_cross_instance_mini_candidates(instances,0,request).candidates.empty());instances[1].pad=&empty;
    instances.push_back({40,nullptr,&empty,&empty});
    const auto unavailable=sla::find_cross_instance_mini_candidates(instances,0,request);CHECK_FALSE(unavailable.evaluated);CHECK(unavailable.unavailable==1);CHECK(unavailable.candidates.empty());
    const double theta=25.*PI/180.;const Eigen::AngleAxisd tilt(theta,Vec3d::UnitY());
    auto tilted_lower=make_cube(12,12,2),tilted_upper=make_cube(12,12,2);
    const double lift=12.*std::sin(theta),separation=2./std::cos(theta)+2.5;
    for(auto& p:tilted_lower.its.vertices)p=(tilt*p.cast<double>()+Vec3d(0,0,lift)).cast<float>();
    for(auto& p:tilted_upper.its.vertices)p=(tilt*p.cast<double>()+Vec3d(0,0,lift+separation)).cast<float>();
    request.upper_penetration=.18;request.lower_penetration=.18;
    const auto angled=sla::find_cross_instance_mini_candidates({{17,&tilted_upper.its,&empty,&empty},{28,&tilted_lower.its,&empty,&empty}},0,request);
    REQUIRE(angled.evaluated);REQUIRE_FALSE(angled.candidates.empty());
    for(const auto& c:angled.candidates)CHECK(c.plan.gap==Catch::Approx(2.5).margin(.005));
}

TEST_CASE("Exact cross-instance miniature replay generates one closed solid and actual native cross sections", "[Model][SLA]")
{
    auto lower=make_cube(10,10,2),upper=make_cube(10,10,2);upper.translate(0.f,0.f,4.5f);
    const indexed_triangle_set empty;
    std::vector<sla::CrossMiniInstanceView> instances={{17,&upper.its,&empty,&empty},{28,&lower.its,&empty,&empty}};
    sla::MiniSupportRequest request;
    const auto initial=sla::find_cross_instance_mini_candidates(instances,0,request);REQUIRE_FALSE(initial.candidates.empty());
    const auto candidate=initial.candidates.front();request.upper=candidate.plan.upper;
    sla::CrossMiniExactRequest exact{28,candidate.plan.lower};
    const auto review=sla::find_cross_instance_mini_candidates(instances,0,request,2.,1,&exact);
    REQUIRE(review.evaluated);REQUIRE(review.candidates.size()==1);CHECK(review.candidates.front().lower_instance==28);
    CHECK((review.candidates.front().plan.upper-candidate.plan.upper).norm()<1.e-6);
    auto mesh=sla::make_cross_mini_solid(review.candidates.front().plan);
    REQUIRE_FALSE(mesh.empty());CHECK(mesh.its.vertices.size()==182);CHECK(mesh.its.indices.size()==360);
    std::map<std::pair<int,int>,int> edges;
    for(const auto& f:mesh.its.indices)for(int i=0;i<3;++i){const int x=f[i],y=f[(i+1)%3];++edges[{std::min(x,y),std::max(x,y)}];}
    for(const auto& entry:edges)CHECK(entry.second==2);
    const double factor=45.*std::sin(2.*PI/45.)*.5,shaft=request.shaft_diameter*.5,tip=request.tip_diameter*.5;
    const auto& a=review.candidates.front().plan.segments[0];const auto& c=review.candidates.front().plan.segments[2];
    const double expected=factor*((a.end.z()-a.start.z())*(tip*tip+tip*shaft+shaft*shaft)/3.+
        (c.start.z()-a.end.z())*shaft*shaft+(c.end.z()-c.start.z())*(shaft*shaft+shaft*tip+tip*tip)/3.);
    CHECK(mesh.volume()==Catch::Approx(expected).margin(.0002));
    const auto path=boost::filesystem::temp_directory_path()/boost::filesystem::unique_path("cross-mini-solid-%%%%-%%%%.stl");
    struct Cleanup {boost::filesystem::path path;~Cleanup(){boost::system::error_code ignored;boost::filesystem::remove(path,ignored);}} cleanup{path};
    REQUIRE(mesh.write_binary(path.string().c_str()));
    std::ifstream stl(path.string(),std::ios::binary);REQUIRE(stl.good());
    std::vector<unsigned char> binary((std::istreambuf_iterator<char>(stl)),std::istreambuf_iterator<char>());
    REQUIRE(binary.size()==84+50*mesh.its.indices.size());
    const size_t count=size_t(binary[80])|(size_t(binary[81])<<8)|(size_t(binary[82])<<16)|(size_t(binary[83])<<24);
    CHECK(count==mesh.its.indices.size());
    const std::vector<float> layers={1.96f,2.25f,3.f,4.25f,4.54f};
    MeshSlicingParamsEx params;params.closing_radius=0.f;
    const auto slices=slice_mesh_ex(mesh.its,layers,params,[](){});
    REQUIRE(slices.size()==layers.size());
    std::vector<double> areas;
    for(const auto& layer:slices){REQUIRE(layer.size()==1);CHECK(layer.front().holes.empty());areas.push_back(area(layer.front())*SCALING_FACTOR*SCALING_FACTOR);}
    CHECK(areas[2]==Catch::Approx(factor*shaft*shaft).margin(.0001));
    CHECK(areas[0]<areas[1]);CHECK(areas[1]<areas[2]);CHECK(areas[4]<areas[3]);CHECK(areas[3]<areas[2]);
    // An unchanged physical shape with a different lower owner is not a
    // replay of the saved request, nor is a displaced lower contact.
    instances[1].id=77;CHECK(sla::find_cross_instance_mini_candidates(instances,0,request,2.,1,&exact).candidates.empty());instances[1].id=28;
    auto moved=lower;moved.translate(0.f,0.f,.2f);instances[1].model=&moved.its;
    CHECK(sla::find_cross_instance_mini_candidates(instances,0,request,2.,1,&exact).candidates.empty());instances[1].model=&lower.its;
    auto invalid=review.candidates.front().plan;invalid.segments[1].start.x()+=.1;
    CHECK(sla::make_cross_mini_solid(invalid).empty());
}

TEST_CASE("Actual SLA current plate cross-model candidate audit does not change source or exposure geometry", "[Model][SLA]")
{
    Model model;auto* a=model.add_object();a->name="Upper true model";
    auto roof=make_cube(10,10,2);roof.translate(0.f,0.f,4.5f);
    auto stand=make_cube(4,4,4.5);stand.translate(-7.f,4.f,0.f);roof.merge(stand);
    a->add_volume(roof,false);auto* ia=a->add_instance();ia->set_offset(Vec3d(35,25,0));
    auto* b=model.add_object();b->name="Lower true model";b->add_volume(make_cube(10,10,2),false);auto* ib=b->add_instance();ib->set_offset(Vec3d(35,25,0));
    auto* c=model.add_object();c->name="Excluded other plate";c->add_volume(make_cube(10,10,2),false);auto* ic=c->add_instance();ic->set_offset(Vec3d(175,25,0));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{ia->id(),ib->id()}));
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));print.set_task(PrintBase::TaskParams{});print.process();print.finalize();REQUIRE(print.exposure_stack_ready());
    const auto layer_count=print.print_layers().size();const auto* upper=print.get_print_object_by_model_object_id(a->id());REQUIRE(upper);
    const auto& upper_mesh=upper->get_mesh_to_print().its;const auto saved_vertices=upper_mesh.vertices;const auto saved_faces=upper_mesh.indices;
    sla::MiniSupportRequest request;const auto audit=print.review_cross_mini_candidates(a->id(),ia->id().id,request);
    REQUIRE(audit.review.evaluated);REQUIRE(audit.labels.size()==2);REQUIRE_FALSE(audit.review.candidates.empty());CHECK(audit.plate_to_selected.matrix().allFinite());
    for(const auto& plan:audit.review.candidates){
        CHECK(plan.upper_instance==ia->id().id);CHECK(plan.lower_instance==ib->id().id);CHECK(plan.plan.gap==Catch::Approx(2.5).margin(.005));
        auto exact_dimensions=request;exact_dimensions.upper=plan.plan.upper;
        const sla::CrossMiniExactRequest exact{plan.lower_instance,plan.plan.lower};
        const auto replay=print.review_cross_mini_candidates(a->id(),ia->id().id,exact_dimensions,2.,1,&exact);
        REQUIRE(replay.review.candidates.size()==1);
        auto solid=sla::make_cross_mini_solid(replay.review.candidates.front().plan);CHECK_FALSE(solid.empty());CHECK(solid.volume()>0.);
        const auto original_contact=audit.plate_to_selected*plan.plan.upper;
        CHECK(sla::IndexedMesh(upper_mesh).squared_distance(original_contact)<1e-6);
    }
    CHECK_FALSE(print.get_print_object_by_model_object_id(c->id())!=nullptr);
    CHECK(upper_mesh.vertices==saved_vertices);CHECK(upper_mesh.indices==saved_faces);CHECK(print.print_layers().size()==layer_count);CHECK(print.exposure_stack_ready());
    CHECK(a->sla_support_points.empty());CHECK(b->sla_support_points.empty());
}

TEST_CASE("Saved cross-model support links are revalidated and merged into actual SLA exposure and project roundtrip", "[Model][SLA]")
{
    Model model;auto* upper=model.add_object();upper->name="Cross support upper";
    auto roof=make_cube(10,10,2);roof.translate(0.f,0.f,4.5f);
    auto stand=make_cube(4,4,4.5);stand.translate(-7.f,4.f,0.f);roof.merge(stand);
    upper->add_volume(roof,false);auto* ui=upper->add_instance();ui->set_offset(Vec3d(35,25,0));
    auto* lower=model.add_object();lower->name="Cross support lower";lower->add_volume(make_cube(10,10,2),false);
    auto* li=lower->add_instance();li->set_offset(Vec3d(35,25,0));
    for(auto* object:{upper,lower})for(const char* key:{"supports_enable","pad_enable","hollowing_enable"})object->config.set_key_value(key,new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.25;options.initial_layer_height.value=.25;options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=400;options.display_pixels_y.value=320;options.display_orientation.value=sladoLandscape;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    DynamicPrintConfig config(static_cast<const SLAPrinterConfig&>(options));
    auto apply=[&](SLAPrint& print,Model& source){print.apply(source,config);print.set_task(PrintBase::TaskParams{});print.process();print.finalize();};
    auto energy=[](const SLAPrint& print){
        uint64_t sum=0;for(size_t i=0;i<print.print_layers().size();++i){const auto bytes=print.exposure_layer(i);
            png::ImageGreyscale raster{};REQUIRE(png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},raster));
            sum+=std::accumulate(raster.buf.begin(),raster.buf.end(),uint64_t(0));}
        return sum;
    };
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);apply(print,model);
    REQUIRE(print.exposure_stack_ready());const auto base_energy=energy(print);CHECK(print.print_statistics().support_used_material==0.);
    sla::MiniSupportRequest dims;dims.shaft_diameter=.9;dims.tip_diameter=.5;dims.upper_penetration=.12;dims.lower_penetration=.12;
    const auto audit=print.review_cross_mini_candidates(upper->id(),ui->id().id,dims);
    REQUIRE(audit.review.evaluated);REQUIRE_FALSE(audit.review.candidates.empty());const auto& candidate=audit.review.candidates.front();
    const auto ut=print.cross_mini_local_to_plate(upper->id(),ui->id().id),lt=print.cross_mini_local_to_plate(lower->id(),li->id().id);REQUIRE(ut);REQUIRE(lt);
    const std::string source_id="aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",target_id="bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
    dims.upper=ut->inverse()*candidate.plan.upper;
    const sla::CrossMiniSavedLink link{target_id,dims,lt->inverse()*candidate.plan.lower};
    const auto encoded=sla::serialize_cross_mini_links({link});REQUIRE_FALSE(encoded.empty());
    std::vector<sla::CrossMiniSavedLink> saved;REQUIRE(sla::parse_cross_mini_links(encoded,saved));REQUIRE(saved.size()==1);
    CHECK(saved.front().lower_identity==target_id);CHECK(saved.front().request.upper.isApprox(dims.upper));CHECK(saved.front().lower_local.isApprox(link.lower_local));
    CHECK_FALSE(sla::parse_cross_mini_links(encoded+" garbage",saved));CHECK(saved.empty());
    CHECK(sla::serialize_cross_mini_links({link,link}).empty());
    upper->config.set_key_value("support_cross_mini_identity",new ConfigOptionString(source_id));
    lower->config.set_key_value("support_cross_mini_identity",new ConfigOptionString(target_id));
    upper->config.set_key_value("support_cross_mini_links",new ConfigOptionString(encoded));
    apply(print,model);REQUIRE(print.exposure_stack_ready());CHECK(print.print_statistics().support_used_material>.25);
    CHECK(print.cross_mini_geometry_stamp()>0);
    const auto linked_energy=energy(print);CHECK(linked_energy>base_energy);
    const auto components=print.geometry_components();REQUIRE_FALSE(components.supports.empty());CHECK(components.supports.its.indices.size()==360);
    CHECK(print.cross_mini_plate_solids().size()==1);
    const Vec3d upper_world=ui->get_matrix()*dims.upper,lower_world=li->get_matrix()*link.lower_local;
    auto check_reopened=[&](Model& reopened,const char* format){
        INFO("Saved cross-model roundtrip: "<<format);
        REQUIRE(reopened.objects.size()==2);
        const auto* new_upper=reopened.objects.front();const auto* new_lower=reopened.objects.back();
        REQUIRE(new_upper->instances.size()==1);REQUIRE(new_lower->instances.size()==1);
        const auto* source=new_upper->config.get().option<ConfigOptionString>("support_cross_mini_links");
        const auto* target=new_lower->config.get().option<ConfigOptionString>("support_cross_mini_identity");
        REQUIRE(source);REQUIRE(target);CHECK(target->value==target_id);
        std::vector<sla::CrossMiniSavedLink> restored;REQUIRE(sla::parse_cross_mini_links(source->value,restored));REQUIRE(restored.size()==1);
        const auto& entry=restored.front();const auto& request=entry.request;
        CHECK(entry.lower_identity==target_id);
        CHECK(request.max_gap==dims.max_gap);CHECK(request.shaft_diameter==dims.shaft_diameter);CHECK(request.tip_diameter==dims.tip_diameter);
        CHECK(request.upper_penetration==dims.upper_penetration);CHECK(request.lower_penetration==dims.lower_penetration);
        CHECK(request.lower_tip_diameter==dims.lower_tip_diameter);CHECK(request.upper_head_length==dims.upper_head_length);CHECK(request.lower_head_length==dims.lower_head_length);
        // Native 3MF may move each raw object origin to its volume center.
        // Require exact physical contact preservation rather than an
        // unchanged byte string in the wrong model-local coordinates.
        const Vec3d reloaded_upper=new_upper->instances.front()->get_matrix()*request.upper,
                    reloaded_lower=new_lower->instances.front()->get_matrix()*entry.lower_local;
        INFO("upper delta "<<(reloaded_upper-upper_world).transpose()<<" lower delta "<<(reloaded_lower-lower_world).transpose());
        REQUIRE((reloaded_upper-upper_world).norm()<.001);
        REQUIRE((reloaded_lower-lower_world).norm()<.001);
        SL1Archive reopened_archive;SLAPrint reopened_print;reopened_print.set_printer(&reopened_archive);apply(reopened_print,reopened);
        REQUIRE(reopened_print.exposure_stack_ready());CHECK(reopened_print.cross_mini_plate_solids().size()==1);
        CHECK(energy(reopened_print)==linked_energy);
    };
    ScopedSlic3rTemporaryDir temp("entropy_cross_mini_3mf");model.set_backup_path((temp.path()/"native-backup").string());
    DynamicPrintConfig full=DynamicPrintConfig::full_print_config();full.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const auto native=(temp.path()/"cross-native.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&full;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"reopened-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    check_reopened(reopened,"native BBS 3MF");
    const auto legacy_file=(temp.path()/"cross-legacy.3mf").string();REQUIRE(store_3mf(legacy_file.c_str(),&model,&full,false));
    Model legacy;DynamicPrintConfig legacy_config;ConfigSubstitutionContext legacy_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy_file.c_str(),legacy_config,legacy_ctxt,&legacy,false));check_reopened(legacy,"legacy 3MF");
    // Actual corrected exposures, including the lower embedded support
    // reaching the common early-layer compensation region.
    const auto original_config=config;
    auto corrected_link=link;corrected_link.request.lower_penetration=.4;
    const auto corrected_encoded=sla::serialize_cross_mini_links({corrected_link});REQUIRE_FALSE(corrected_encoded.empty());
    for(auto* object:{upper,lower})object->config.set_key_value("faded_layers",new ConfigOptionInt(8));
    upper->config.set_key_value("support_cross_mini_links",new ConfigOptionString(""));
    config.set_key_value("absolute_correction",new ConfigOptionFloat(.025));
    config.set_key_value("elefant_foot_compensation",new ConfigOptionFloat(.03));
    SL1Archive corrected_archive;SLAPrint corrected;corrected.set_printer(&corrected_archive);
    apply(corrected,model);REQUIRE(corrected.exposure_stack_ready());const auto corrected_base=energy(corrected);
    upper->config.set_key_value("support_cross_mini_links",new ConfigOptionString(corrected_encoded));
    apply(corrected,model);REQUIRE(corrected.exposure_stack_ready());CHECK(corrected.print_statistics().support_used_material>.25);
    CHECK(energy(corrected)>corrected_base);const auto positive_material=corrected.print_statistics().support_used_material;
    config.set_key_value("absolute_correction",new ConfigOptionFloat(-.025));
    apply(corrected,model);REQUIRE(corrected.exposure_stack_ready());CHECK(corrected.print_statistics().support_used_material>0.);
    CHECK(corrected.print_statistics().support_used_material<positive_material);
    upper->config.set_key_value("faded_layers",new ConfigOptionInt(10));
    SL1Archive mismatch_archive;SLAPrint mismatch;mismatch.set_printer(&mismatch_archive);
    CHECK_THROWS(apply(mismatch,model));CHECK_FALSE(mismatch.exposure_stack_ready());
    upper->config.set_key_value("faded_layers",new ConfigOptionInt(8));
    // Third real current-plate model with a wall 0.04 mm outside the
    // nominal 0.45 mm shaft. The original geometry has clearance, but
    // positive actual XY correction enlarges both exposed sections.
    const auto center=candidate.plan.upper;
    auto wall=make_cube(.2,.2,1.4);const auto wb=wall.bounding_box();
    wall.translate(float(center.x()+.49-wb.min.x()),float(center.y()-.1-wb.min.y()),float(2.4-wb.min.z()));
    auto foot=make_cube(.5,.5,2.4);const auto fb=foot.bounding_box();
    foot.translate(float(center.x()+2.-fb.min.x()),float(center.y()-.25-fb.min.y()),float(-fb.min.z()));wall.merge(foot);
    auto* third=model.add_object();third->name="Actual correction-only obstacle";third->add_volume(wall,false);third->add_instance();
    config.set_key_value("absolute_correction",new ConfigOptionFloat(0.));config.set_key_value("elefant_foot_compensation",new ConfigOptionFloat(0.));
    SL1Archive collision_archive;SLAPrint collision;collision.set_printer(&collision_archive);
    apply(collision,model);REQUIRE(collision.exposure_stack_ready());
    config.set_key_value("absolute_correction",new ConfigOptionFloat(.025));
    CHECK_THROWS(apply(collision,model));CHECK_FALSE(collision.exposure_stack_ready());
    REQUIRE(model.delete_object(third));
    config=original_config;
    for(auto* object:{upper,lower})object->config.set_key_value("faded_layers",new ConfigOptionInt(options.faded_layers.value));
    upper->config.set_key_value("support_cross_mini_links",new ConfigOptionString(encoded));
    // Real lower model displacement invalidates the exact stored contact;
    // an ordinary complete slice must not silently lose the saved support.
    li->set_offset(Vec3d(35.4,25,0));
    SL1Archive bad_archive;SLAPrint bad;bad.set_printer(&bad_archive);CHECK_THROWS(apply(bad,model));CHECK_FALSE(bad.exposure_stack_ready());
    li->set_offset(Vec3d(35,25,0));
    SL1Archive excluded_archive;SLAPrint excluded;excluded.set_printer(&excluded_archive);
    REQUIRE(excluded.set_plate_context(Point(0,0),std::vector<ObjectID>{ui->id()}));CHECK_THROWS(apply(excluded,model));CHECK_FALSE(excluded.exposure_stack_ready());
    auto* duplicate=model.add_object();duplicate->name="Duplicated cross support identity";duplicate->add_volume(make_cube(4,4,2),false);
    duplicate->add_instance()->set_offset(Vec3d(65,25,0));duplicate->config.set_key_value("support_cross_mini_identity",new ConfigOptionString("cccccccccccccccccccccccccccccccc"));
    SL1Archive duplicate_archive;SLAPrint duplicate_print;duplicate_print.set_printer(&duplicate_archive);
    REQUIRE(duplicate_print.set_plate_context(Point(0,0),std::vector<ObjectID>{ui->id(),li->id()}));
    apply(duplicate_print,model);REQUIRE(duplicate_print.exposure_stack_ready());CHECK(energy(duplicate_print)==linked_energy);
    // A metadata-only duplicate on a different plate must invalidate the
    // already complete exposure, not simply be ignored as inactive.
    duplicate->config.set_key_value("support_cross_mini_identity",new ConfigOptionString(target_id));
    CHECK_THROWS(apply(duplicate_print,model));CHECK_FALSE(duplicate_print.exposure_stack_ready());
    CHECK(duplicate_print.cross_mini_geometry_stamp()==0);
    REQUIRE(model.delete_object(duplicate));
    // Clearing the link restores the real original exposure and support cost.
    upper->config.set_key_value("support_cross_mini_links",new ConfigOptionString(""));
    apply(print,model);REQUIRE(print.exposure_stack_ready());CHECK(print.print_statistics().support_used_material==0.);CHECK(energy(print)==base_energy);
}

TEST_CASE("SLA miniature supports verify tilted planar contact footprints and sufficient penetration", "[Model][SLA]")
{
    auto make_tilted=[](double angle){
        const double theta=angle*PI/180.;
        const Eigen::AngleAxisd rotate(theta,Vec3d::UnitY());
        auto lower=make_cube(12,12,2),upper=make_cube(12,12,2);
        const double lift=12.*std::sin(theta),separation=2./std::cos(theta)+2.5;
        for(auto& p:lower.its.vertices)p=(rotate*p.cast<double>()+Vec3d(0,0,lift)).cast<float>();
        for(auto& p:upper.its.vertices)p=(rotate*p.cast<double>()+Vec3d(0,0,lift+separation)).cast<float>();
        const Vec3d target=rotate*Vec3d(6,6,0)+Vec3d(0,0,lift+separation);
        its_merge(lower.its,upper.its);return std::make_pair(std::move(lower.its),target);
    };
    auto fixture=make_tilted(25.);
    const sla::IndexedMesh model(fixture.first);
    sla::MiniSupportRequest request;request.upper=fixture.second;request.upper_penetration=.18;request.lower_penetration=.18;
    const auto plan=sla::plan_mini_support(model,request,0.);
    REQUIRE(plan);CHECK(plan->gap==Catch::Approx(2.5).margin(.005));
    CHECK(plan->upper.isApprox(fixture.second,1.e-5));
    CHECK(plan->lower.x()==Catch::Approx(fixture.second.x()).margin(.001));
    CHECK(plan->segments.front().start.z()==Catch::Approx(plan->lower.z()-.18).margin(.001));
    CHECK(plan->segments.back().end.z()==Catch::Approx(plan->upper.z()+.18).margin(.001));
    auto asym=request;asym.lower_tip_diameter=.25;asym.upper_head_length=.55;asym.lower_head_length=.3;
    const auto asym_plan=sla::plan_mini_support(model,asym,0.);REQUIRE(asym_plan);
    CHECK(asym_plan->segments.front().start_radius==Catch::Approx(.125));
    auto too_short_head=asym;too_short_head.lower_head_length=.05;CHECK_FALSE(sla::plan_mini_support(model,too_short_head,0.));
    auto inadequate=request;inadequate.upper_penetration=.02;CHECK_FALSE(sla::plan_mini_support(model,inadequate,0.));
    inadequate=request;inadequate.lower_penetration=.02;CHECK_FALSE(sla::plan_mini_support(model,inadequate,0.));
    auto too_short=request;too_short.max_gap=2.;CHECK_FALSE(sla::plan_mini_support(model,too_short,0.));
    auto steep=make_tilted(65.);auto steep_request=request;steep_request.upper=steep.second;steep_request.upper_penetration=.4;steep_request.lower_penetration=.4;
    CHECK_FALSE(sla::plan_mini_support(sla::IndexedMesh(steep.first),steep_request,0.));
    auto blocked=fixture.first;auto obstacle=make_cube(.12,.12,.4);
    obstacle.translate(float(plan->upper.x()+.08),float(plan->upper.y()+.08),float((plan->lower.z()+plan->upper.z())*.5));
    its_merge(blocked,obstacle.its);CHECK_FALSE(sla::plan_mini_support(sla::IndexedMesh(blocked),request,0.));
    const auto candidates=sla::find_mini_support_candidates(model,request,0.,nullptr,2.,64);
    REQUIRE_FALSE(candidates.plans.empty());for(const auto& item:candidates.plans)CHECK(item.gap==Catch::Approx(2.5).margin(.005));
    sla::SupportTreeConfig cfg;cfg.enabled=true;cfg.object_elevation_mm=0.;cfg.manual_mini_supports={request};
    const auto tree=sla::SupportTree::create(sla::SupportableMesh(fixture.first,{},cfg));REQUIRE(tree);
    REQUIRE_FALSE(tree->retrieve_mesh(sla::MeshType::Support).indices.empty());
    const float middle=float((plan->upper.z()+plan->lower.z())*.5);
    const auto sections=tree->slice({middle},0.f);REQUIRE(sections.size()==1);REQUIRE(sections.front().size()==1);
    CHECK(sections.front().front().area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(PI*.25*.25).margin(.015));
}

TEST_CASE("SLA contact classes preserve native island flags without guessing other provenance", "[Model][SLA]")
{
    const sla::SupportPoints points{
        sla::SupportPoint(Vec3f(1,2,3),.2f,true),
        sla::SupportPoint(Vec3f(4,5,6),.3f,false),
        sla::SupportPoint(Vec3f(7,8,9),.4f,true),
        sla::SupportPoint(Vec3f(10,11,12),.5f,false)
    };
    const auto original=points;
    const auto counts=sla::contact_class_counts(points);
    CHECK(counts[0]==2);CHECK(counts[1]==2);
    CHECK(sla::contact_class(points[0])==sla::ContactClass::IslandFlag);
    CHECK(sla::contact_class(points[1])==sla::ContactClass::OtherUnclassified);
    const auto empty=sla::contact_class_counts({});
    CHECK(empty[0]==0);CHECK(empty[1]==0);
    CHECK(points==original);
}

TEST_CASE("SLA current plate source preflight distinguishes outside floating topology and possible box overlap", "[Model][SLA]")
{
    auto cube=make_cube(10,10,10).its;
    auto open=cube;
    open.indices.erase(std::remove_if(open.indices.begin(),open.indices.end(),[&](const auto& f){
        return open.vertices[size_t(f[0])].z()>9.99f&&open.vertices[size_t(f[1])].z()>9.99f&&open.vertices[size_t(f[2])].z()>9.99f;
    }),open.indices.end());
    auto world=[](const Vec3d& offset){auto t=Transform3d::Identity();t.translation()=offset;return t;};
    std::vector<sla::PlatePreflightSource> sources{
        {1,101,"first",&cube,world(Vec3d(5,5,0)),true},
        {1,102,"second copy",&cube,world(Vec3d(10,5,1)),true},
        {2,201,"open outside",&open,world(Vec3d(35,20,0)),false},
        {3,301,"unknown",nullptr,Transform3d::Identity(),true}
    };
    const auto review=sla::analyze_native_plate_preflight(sources,Vec3d::Zero(),Vec3d(40,40,40));
    REQUIRE(review.evaluated);CHECK_FALSE(review.limited);CHECK(review.checked==3);CHECK(review.unknown==1);
    CHECK(review.outside==1);CHECK(review.lifted==1);CHECK(review.topology_risks==1);REQUIRE(review.entries.size()==4);
    CHECK(review.entries[0].lo.isApprox(Vec3d(5,5,0),1e-8));CHECK(review.entries[0].hi.isApprox(Vec3d(15,15,10),1e-8));
    CHECK(review.entries[1].lifted);CHECK(review.entries[2].outside);CHECK(review.entries[2].topology.boundary==4);
    CHECK_FALSE(review.entries[3].checked);REQUIRE(review.possible_overlaps.size()==1);
    CHECK(review.possible_overlaps.front().first==0);CHECK(review.possible_overlaps.front().second==1);
    CHECK(review.possible_overlaps.front().positive_overlap.isApprox(Vec3d(5,10,9),1e-8));
    sources[1].world=world(Vec3d(15,5,0)); // touching faces are not positive box overlap
    const auto separated=sla::analyze_native_plate_preflight(sources,Vec3d::Zero(),Vec3d(40,40,40));
    REQUIRE(separated.evaluated);CHECK(separated.possible_overlaps.empty());CHECK(separated.lifted==0);
    cube.vertices.push_back(Vec3f(500,500,500)); // not referenced by actual geometry
    const auto unreferenced=sla::analyze_native_plate_preflight({sources.front()},Vec3d::Zero(),Vec3d(40,40,40));
    REQUIRE(unreferenced.evaluated);CHECK(unreferenced.outside==0);
    std::vector<sla::PlatePreflightSource> too_many(65,sources.front());
    const auto limited=sla::analyze_native_plate_preflight(too_many,Vec3d::Zero(),Vec3d(40,40,40));
    CHECK(limited.limited);CHECK(limited.unknown==65);CHECK(limited.checked==0);
}

TEST_CASE("SLA mesh inspection removes exact duplicate and degenerate facets and closes isolated planar openings", "[Model][SLA]")
{
    auto open=make_cube(10,10,10).its;
    open.indices.erase(std::remove_if(open.indices.begin(),open.indices.end(),[&](const auto& f){
        return open.vertices[size_t(f[0])].z()>9.99f&&open.vertices[size_t(f[1])].z()>9.99f&&open.vertices[size_t(f[2])].z()>9.99f;
    }),open.indices.end());
    REQUIRE(open.indices.size()==10);
    const auto original=open;
    const auto face=open.indices.front();
    open.vertices.push_back(open.vertices[size_t(face[0])]);
    open.indices.emplace_back(int(open.vertices.size()-1),face[1],face[2]);
    open.indices.emplace_back(face[0],face[0],face[1]);
    const auto bad=sla::inspect_native_mesh(open);
    REQUIRE(bad.evaluated);CHECK(bad.duplicate==1);CHECK(bad.degenerate==1);
    const auto clean=sla::repair_native_mesh(open,Transform3d::Identity(),false);
    REQUIRE(clean.evaluated);CHECK(clean.changed);CHECK(clean.removed_duplicate==1);CHECK(clean.removed_degenerate==1);
    CHECK(clean.after.boundary==4);CHECK(clean.after.nonmanifold==0);CHECK(clean.after.winding==0);CHECK(clean.mesh.indices.size()==10);
    const auto filled=sla::repair_native_mesh(open,Transform3d::Identity(),true);
    REQUIRE(filled.evaluated);CHECK(filled.changed);CHECK(filled.filled_loops==1);CHECK(filled.after.boundary==0);
    CHECK(filled.after.nonmanifold==0);CHECK(filled.after.winding==0);CHECK(filled.mesh.indices.size()==12);
    CHECK(its_volume(filled.mesh)==Catch::Approx(1000.).margin(.001));CHECK(open.indices.size()==12);
    auto bent=original;
    auto top=std::find_if(bent.vertices.begin(),bent.vertices.end(),[](const auto& p){return p.z()>9.99f;});
    REQUIRE(top!=bent.vertices.end());top->z()+=.1f;
    const auto bent_result=sla::repair_native_mesh(bent,Transform3d::Identity(),true);
    REQUIRE(bent_result.evaluated);CHECK(bent_result.filled_loops==0);CHECK(bent_result.after.boundary==4);CHECK_FALSE(bent_result.changed);
    auto winding=original;std::swap(winding.indices.front()[0],winding.indices.front()[1]);
    const auto conflicts=sla::repair_native_mesh(winding,Transform3d::Identity(),true);
    REQUIRE(conflicts.evaluated);CHECK(conflicts.after.winding>0);CHECK(conflicts.fill_blocked);CHECK(conflicts.filled_loops==0);
    auto nested=original;auto inner=make_cube(6,6,10).its;
    inner.indices.erase(std::remove_if(inner.indices.begin(),inner.indices.end(),[&](const auto& f){return inner.vertices[size_t(f[0])].z()>9.99f&&inner.vertices[size_t(f[1])].z()>9.99f&&inner.vertices[size_t(f[2])].z()>9.99f;}),inner.indices.end());
    for(auto& p:inner.vertices)p+=Vec3f(2,2,0);
    its_merge(nested,inner);
    const auto nested_result=sla::repair_native_mesh(nested,Transform3d::Identity(),true);
    REQUIRE(nested_result.evaluated);CHECK(nested_result.filled_loops==0);CHECK(nested_result.skipped_loops==2);CHECK(nested_result.after.boundary==8);
    indexed_triangle_set concave;
    const std::array<Vec2f,6> polygon{Vec2f(0,0),Vec2f(4,0),Vec2f(4,1),Vec2f(1,1),Vec2f(1,4),Vec2f(0,4)};
    for(float z:{0.f,3.f})for(const auto& p:polygon)concave.vertices.emplace_back(p.x(),p.y(),z);
    for(int i=0;i<6;++i){const int j=(i+1)%6;concave.indices.emplace_back(i,j,j+6);concave.indices.emplace_back(i,j+6,i+6);}
    for(const auto& f:std::array<Vec3i32,4>{Vec3i32(0,2,1),Vec3i32(0,3,2),Vec3i32(0,5,3),Vec3i32(3,5,4)})concave.indices.push_back(f);
    const auto concave_result=sla::repair_native_mesh(concave,Transform3d::Identity(),true);
    REQUIRE(concave_result.evaluated);CHECK(concave_result.filled_loops==1);CHECK(concave_result.after.boundary==0);
    CHECK(its_volume(concave_result.mesh)==Catch::Approx(21.).margin(.001));
    auto invalid=original;invalid.indices.front()[0]=999999;
    CHECK_FALSE(sla::inspect_native_mesh(invalid).evaluated);CHECK_FALSE(sla::repair_native_mesh(invalid,Transform3d::Identity(),true).evaluated);
}

TEST_CASE("SLA original world Z and world X Y tilt preserve the actual physical inward drain axis", "[Model][SLA]")
{
    const auto down=sla::drain_world_direction(Vec3d::UnitZ(),2,0.,0.);
    REQUIRE(down);CHECK(down->axis.isApprox(-Vec3d::UnitZ(),1e-8));CHECK(down->tilt_degrees==Catch::Approx(0.));
    const auto up=sla::drain_world_direction(-Vec3d::UnitZ(),3,0.,0.);
    REQUIRE(up);CHECK(up->axis.isApprox(Vec3d::UnitZ(),1e-8));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::UnitZ(),3,0.,0.));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::UnitX(),2,0.,0.));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::UnitZ(),2,80.,0.));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::UnitZ(),2,81.,0.));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::Zero(),2,0.,0.));
    CHECK_FALSE(sla::drain_world_direction(Vec3d::UnitZ(),0,0.,0.));
    const double x=10.*PI/180.,y=-5.*PI/180.;
    // Independent explicit XYZ Euler equation applied to -Z.
    const Vec3d expected(-std::sin(y),std::sin(x)*std::cos(y),-std::cos(x)*std::cos(y));
    const auto tilted=sla::drain_world_direction(Vec3d::UnitZ(),2,10.,-5.);
    REQUIRE(tilted);CHECK(tilted->axis.isApprox(expected,1e-8));
    const auto follows_normal=sla::drain_world_direction(Vec3d(.2,0,1).normalized(),1,10.,-5.);
    REQUIRE(follows_normal);CHECK((follows_normal->axis-tilted->axis).norm()>.1);
    Transform3d scene=Transform3d::Identity();scene.linear()=Eigen::AngleAxisd(.4,Vec3d::UnitZ()).toRotationMatrix()*Vec3d(-2.,1.5,1.).asDiagonal();scene.translation()=Vec3d(30,40,5);
    const auto hole=sla::drain_hole_from_surface(scene,Vec3d(25,25,20),Vec3d::UnitZ(),4.,5.,tilted->tilt_degrees,tilted->azimuth_degrees);
    REQUIRE(hole);CHECK((scene.linear().inverse().transpose()*hole->normal.cast<double>()).normalized().isApprox(expected,1e-6));
    const auto cube=make_cube(20,20,20);
    const auto through=sla::through_drain_hole_from_surface(cube,Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),2.,down->tilt_degrees,down->azimuth_degrees);
    REQUIRE(through);CHECK(through->normal.cast<double>().isApprox(-Vec3d::UnitZ(),1e-6));CHECK(through->height>20.);
    const auto through_up=sla::through_drain_hole_from_surface(cube,Transform3d::Identity(),Vec3d(10,10,0),-Vec3d::UnitZ(),2.,up->tilt_degrees,up->azimuth_degrees);
    REQUIRE(through_up);CHECK(through_up->normal.cast<double>().isApprox(Vec3d::UnitZ(),1e-6));CHECK(through_up->height>20.);
}

TEST_CASE("SLA custom polygon drain uses actual rotated facets, physical slices and project records", "[Model][SLA]")
{
    sla::DrainHole h(Vec3f::Zero(),Vec3f::UnitZ(),2.f,6.f);
    REQUIRE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),6,0.));
    REQUIRE(h.polygon_sides==6);CHECK(h.effective_sides()==6);
    auto mesh=h.to_mesh();REQUIRE(its_num_open_edges(mesh)==0);CHECK(mesh.vertices.size()==14);
    const double area_scale=3.*std::sin(PI/3.);
    CHECK(its_volume(mesh)==Catch::Approx(area_scale*4.*6.).margin(.001));
    CHECK(h.is_inside(Vec3f(1.9f,0,3)));CHECK_FALSE(h.is_inside(Vec3f(2.1f,0,3)));
    std::array<std::pair<float,Vec3d>,2> hits;
    REQUIRE(h.get_intersections(Vec3f(-10,0,3),Vec3f::UnitX(),hits));
    CHECK(hits[0].first==Catch::Approx(8.));CHECK(hits[1].first==Catch::Approx(12.));
    REQUIRE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),6,30.));
    CHECK(h.polygon_rotation_deg==Catch::Approx(30.).margin(.0001));
    CHECK_FALSE(h.is_inside(Vec3f(1.9f,0,3)));CHECK(h.is_inside(Vec3f(1.7f,0,3)));
    REQUIRE(h.get_intersections(Vec3f(-10,0,3),Vec3f::UnitX(),hits));
    CHECK(hits[0].first==Catch::Approx(10.-std::sqrt(3.)).margin(.0001));CHECK(hits[1].first==Catch::Approx(10.+std::sqrt(3.)).margin(.0001));
    CHECK_FALSE(h.get_intersections(Vec3f(-10,0,0),Vec3f::UnitX(),hits));
    CHECK(h.matches_polygon_wall(Vec3d(std::sqrt(3.),0,3),Vec3f::UnitX()));
    CHECK_FALSE(h.matches_polygon_wall(Vec3d(1.,0,3),Vec3f::UnitX()));
    CHECK_FALSE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),5,0.));
    CHECK_FALSE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),6,361.));
    CHECK_FALSE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),0,30.));
    Transform3d mirrored=Transform3d::Identity();mirrored.linear()=Vec3d(-2.,1.5,1.).asDiagonal();
    REQUIRE(sla::set_drain_polygon_profile(h,mirrored,7,41.));
    const auto phase=sla::transformed_drain_polygon_phase(h,mirrored,Vec3d::UnitZ());REQUIRE(phase);
    CHECK(*phase==Catch::Approx(41.).margin(.0001));
    REQUIRE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),96,-60.));
    CHECK(h.to_mesh().vertices.size()==194);
    REQUIRE(sla::set_drain_polygon_profile(h,Transform3d::Identity(),6,30.));
    h.end_radius=1.f;
    const auto tapered=h.to_mesh();CHECK(its_volume(tapered)==Catch::Approx(area_scale*6./3.*7.).margin(.001));
    const auto plugs=sla::make_drain_plug_layout({h},{true},.15,3.,20.,20.);
    REQUIRE(plugs);CHECK(plugs->entries.front().radius_mm==Catch::Approx(std::cos(PI/6.)-.15));
    CHECK(sla::DrainHole(Vec3f::Zero(),Vec3f::UnitZ(),2.f,6.f).effective_sides()==32);

    const auto cube=make_cube(20,20,20);
    auto hole=sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,8.,0.,0.,2.);
    REQUIRE(hole);REQUIRE(sla::set_drain_polygon_profile(*hole,Transform3d::Identity(),6,30.));
    const auto oriented=sla::reorient_drain_holes(cube,Transform3d::Identity(),{*hole},{true},20.,0.);
    REQUIRE(oriented);CHECK(oriented->front().polygon_sides==6);CHECK(oriented->front().polygon_rotation_deg==hole->polygon_rotation_deg);
    Model model;auto* object=model.add_object();object->add_volume(cube,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));object->sla_drain_holes={*hole};
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    auto check_slices=[&](Model& source,const DynamicPrintConfig& config,const char* source_kind){
        INFO(source_kind);
        SL1Archive archive;SLAPrint print;print.set_printer(&archive);print.apply(source,config);
        print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
        REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
        const auto* po=print.objects().front();const auto cutters=po->transformed_drainhole_points();REQUIRE(cutters.size()==1);
        CHECK(cutters.front().polygon_sides==6);CHECK(cutters.front().to_mesh().vertices.size()==14);
        const auto anchor=po->trafo()*source.objects.front()->sla_drain_holes.front().pos.cast<double>();
        size_t checked=0;
        for(const auto& rec:po->get_slice_index()){
            const double depth=anchor.z()-rec.slice_level();if(depth<.1||depth>7.9)continue;
            const auto& section=rec.get_slice(soModel);REQUIRE(section.size()==1);REQUIRE(section.front().holes.size()==1);
            const double r=3.-depth/4.;
            const double area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
            CHECK(area==Catch::Approx(area_scale*r*r).margin(.12));++checked;
        }
        CHECK(checked==16);
    };
    check_slices(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)),"original polygon slice");
    ScopedSlic3rTemporaryDir temp("entropy_polygon_drain");
    model.set_backup_path((temp.path()/"native-backup").string());
    DynamicPrintConfig save_config=DynamicPrintConfig::full_print_config();save_config.apply(static_cast<const SLAPrinterConfig&>(options),true);
    save_config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    // Persist the actual SLA process heights explicitly; full_print_config
    // also contains generic FDM defaults and must not silently use 0.2mm.
    save_config.set_key_value("layer_height",new ConfigOptionFloat(.5));
    save_config.set_key_value("initial_layer_height",new ConfigOptionFloat(.5));
    auto check_saved=[&](Model& reopened,const DynamicPrintConfig& cfg,const char* source_kind){
        INFO(source_kind);
        const auto* layer=cfg.option<ConfigOptionFloat>("layer_height");
        const auto* initial=cfg.option<ConfigOptionFloat>("initial_layer_height");
        REQUIRE(layer);REQUIRE(initial);CHECK(layer->value==Catch::Approx(.5));CHECK(initial->value==Catch::Approx(.5));
        REQUIRE(reopened.objects.size()==1);const auto& records=reopened.objects.front()->sla_drain_holes;REQUIRE(records.size()==1);
        CHECK(records.front().polygon_sides==6);CHECK(records.front().polygon_rotation_deg==Catch::Approx(hole->polygon_rotation_deg));
        CHECK(records.front().end_radius==Catch::Approx(hole->end_radius));check_slices(reopened,cfg,source_kind);
    };
    const std::string native=(temp.path()/"polygon-native.3mf").string();
    StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&save_config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig cfg;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool is_bbl=false,is_orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&cfg,&ctxt,&reopened,&plates,&presets,&is_bbl,&is_orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));check_saved(reopened,cfg,"native polygon project reopened");
    const std::string legacy=(temp.path()/"polygon-legacy.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&save_config,false));
    Model legacy_model;DynamicPrintConfig legacy_cfg;ConfigSubstitutionContext legacy_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),legacy_cfg,legacy_ctxt,&legacy_model,false));
    // The existing legacy reader intentionally imports geometry/drain
    // records, not Metadata/Slic3r_PE.config. Native BBS 3MF above must
    // preserve the process values. For independent legacy geometry
    // verification explicitly reslice with the identical known SLA process.
    REQUIRE_FALSE(legacy_cfg.has("layer_height"));
    REQUIRE_FALSE(legacy_cfg.has("initial_layer_height"));
    check_saved(legacy_model,save_config,"legacy polygon geometry reopened, identical explicit SLA process");

    // Mixed metadata matters: a v3 object can contain old round holes, and
    // legacy 3MF promotes the whole drain entry. Verify both new readers
    // really retain ordinary holes too, including a round-only second object.
    const auto ordinary=sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(4,4,20),Vec3d::UnitZ(),2.,8.);
    REQUIRE(ordinary);REQUIRE(ordinary->polygon_sides==0);
    object->sla_drain_holes.push_back(*ordinary);
    auto* other=model.add_object();other->add_volume(cube,false);other->add_instance()->set_offset(Vec3d(55.,25.,0.));
    other->sla_drain_holes={*ordinary};
    const auto check_mixed=[&](Model& saved,const DynamicPrintConfig& config,const char* kind){
        INFO(kind);REQUIRE(saved.objects.size()==2);
        const ModelObject* mixed=nullptr;const ModelObject* round_only=nullptr;
        for(const auto* o:saved.objects){if(o->sla_drain_holes.size()==2)mixed=o;else if(o->sla_drain_holes.size()==1)round_only=o;}
        REQUIRE(mixed);REQUIRE(round_only);
        const auto& group=mixed->sla_drain_holes;
        const auto polygon=std::find_if(group.begin(),group.end(),[](const auto& v){return v.polygon_sides==6;});
        REQUIRE(polygon!=group.end());
        CHECK(polygon->polygon_rotation_deg==Catch::Approx(hole->polygon_rotation_deg));
        CHECK(polygon->end_radius==Catch::Approx(hole->end_radius));
        const auto round=std::find_if(group.begin(),group.end(),[](const auto& v){return v.polygon_sides==0;});
        REQUIRE(round!=group.end());
        CHECK(round->radius==Catch::Approx(ordinary->radius));CHECK(round->height==Catch::Approx(ordinary->height));
        CHECK(round_only->sla_drain_holes.front().polygon_sides==0);CHECK(round_only->sla_drain_holes.front().radius==Catch::Approx(ordinary->radius));
        SL1Archive archive2;SLAPrint print2;print2.set_printer(&archive2);print2.apply(saved,config);
        print2.set_task(PrintBase::TaskParams{});print2.process();print2.finalize();REQUIRE(print2.exposure_stack_ready());REQUIRE(print2.objects().size()==2);
        const double round_area=16.*std::sin(2.*PI/32.);
        for(const auto* po:print2.objects()){
            const auto& saved_holes=po->model_object()->sla_drain_holes;
            REQUIRE((saved_holes.size()==1||saved_holes.size()==2));
            const auto anchor=po->trafo()*saved_holes.front().pos.cast<double>();
            size_t checked=0;
            for(const auto& rec:po->get_slice_index()){
                const double depth=anchor.z()-rec.slice_level();if(depth<.1||depth>7.9)continue;
                const auto& section=rec.get_slice(soModel);REQUIRE(section.size()==1);REQUIRE(section.front().holes.size()==saved_holes.size());
                std::vector<double> actual,expected{round_area};
                for(const auto& cutout:section.front().holes)actual.push_back(std::abs(cutout.area())*SCALING_FACTOR*SCALING_FACTOR);
                if(saved_holes.size()==2){const double r=3.-depth/4.;expected.push_back(area_scale*r*r);}
                std::sort(actual.begin(),actual.end());std::sort(expected.begin(),expected.end());
                for(size_t k=0;k<expected.size();++k)CHECK(actual[k]==Catch::Approx(expected[k]).margin(.12));
                ++checked;
            }
            CHECK(checked==16);
        }
    };
    const std::string mixed_native=(temp.path()/"mixed-native.3mf").string();sp.path=mixed_native.c_str();REQUIRE(store_bbs_3mf(sp));
    Model mn;mn.set_backup_path((temp.path()/"mixed-loaded-backup").string());DynamicPrintConfig mn_cfg;ConfigSubstitutionContext mn_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs mn_plates;std::vector<Preset*> mn_presets;ScopeGuard mn_cleanup([&]{release_PlateData_list(mn_plates);for(auto* preset:mn_presets)delete preset;});
    bool mn_bbl=false,mn_orca=false;Semver mn_version;
    REQUIRE(load_bbs_3mf(mixed_native.c_str(),&mn_cfg,&mn_ctxt,&mn,&mn_plates,&mn_presets,&mn_bbl,&mn_orca,&mn_version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));check_mixed(mn,mn_cfg,"mixed native v3 and round-only project");
    const std::string mixed_legacy=(temp.path()/"mixed-legacy.3mf").string();REQUIRE(store_3mf(mixed_legacy.c_str(),&model,&save_config,false));
    Model ml;DynamicPrintConfig ml_cfg;ConfigSubstitutionContext ml_ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(mixed_legacy.c_str(),ml_cfg,ml_ctxt,&ml,false));REQUIRE_FALSE(ml_cfg.has("layer_height"));check_mixed(ml,save_config,"mixed legacy v3 geometry, identical explicit SLA process");
}

TEST_CASE("SLA tilted taper clears tangent cap and preserves actual oblique frustum sections", "[Model][SLA]")
{
    const double cosine=std::cos(30.*PI/180.),sine=std::sin(30.*PI/180.);
    const auto extension=sla::tapered_drain_cap_extension(3.,1.,8.,cosine);
    REQUIRE(extension);
    CHECK(*extension==Catch::Approx((cosine+3.*sine)/(cosine-.25*sine)));
    CHECK(*extension*cosine-(3.+.25*(*extension))*sine>=cosine-1.e-8);
    CHECK_FALSE(sla::tapered_drain_cap_extension(3.,1.,2.,.5).has_value());
    CHECK_FALSE(sla::tapered_drain_cap_extension(15.,.25,15.,.5).has_value());
    const auto hole=sla::drain_hole_from_surface(Transform3d::Identity(),Vec3d(10,10,20),Vec3d::UnitZ(),6.,8.,30.,0.,2.);
    REQUIRE(hole);
    REQUIRE(hole->tapered());
    CHECK(hole->normal.cast<double>().isApprox(Vec3d(sine,0.,-cosine),1.e-6));
    CHECK(hole->radius==Catch::Approx(3.));
    CHECK(hole->end_radius==Catch::Approx(1.));
    CHECK(hole->height==Catch::Approx(8.));
    const auto mesh=make_cube(20,20,20);
    const sla::IndexedMesh surface(mesh);
    const auto actual_extension=sla::verified_tapered_drain_entry_extension(surface,*hole);
    REQUIRE(actual_extension);CHECK(*actual_extension==Catch::Approx(*extension));
    Model model;
    auto* object=model.add_object();object->add_volume(mesh,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->sla_drain_holes={*hole};
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;
    options.hollowing_enable.value=false;options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
    const auto* po=print.objects().front();
    const auto cutters=po->transformed_drainhole_points();
    REQUIRE(cutters.size()==1);
    const auto& cutter=cutters.front();
    const Vec3d anchor=po->trafo()*hole->pos.cast<double>(),axis=cutter.normal.cast<double>();
    CHECK(cutter.height==Catch::Approx(8.+*extension).margin(.001));
    CHECK(cutter.radius==Catch::Approx(3.+.25*(*extension)).margin(.001));
    CHECK(cutter.end_radius==Catch::Approx(1.));
    CHECK((cutter.pos.cast<double>()+axis*double(cutter.height)).isApprox(anchor+axis*8.,1.e-5));
    CHECK((anchor-cutter.pos.cast<double>()).isApprox(axis*(*extension),1.e-5));
    // Independently intersect the original 32 physical tapered side edges
    // with each complete horizontal section and check its polygon area.
    const auto rotation=Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(),axis.normalized());
    size_t checked=0;
    for(const auto& record:po->get_slice_index()) {
        std::vector<Vec3d> ring;
        for(int i=0;i<32;++i) {
            const double phi=2.*PI*i/32.;
            const Vec3d radial=rotation*Vec3d(std::cos(phi),std::sin(phi),0.);
            const Vec3d a=anchor+3.*radial,b=anchor+8.*axis+radial;
            const double t=(record.slice_level()-a.z())/(b.z()-a.z());
            if(t<=.001 || t>=.999){ring.clear();break;}
            ring.push_back(a+t*(b-a));
        }
        if(ring.size()!=32)continue;
        double area=0.;
        for(size_t i=0;i<ring.size();++i){const auto& a=ring[i];const auto& b=ring[(i+1)%ring.size()];area+=a.x()*b.y()-b.x()*a.y();}
        const auto& section=record.get_slice(soModel);
        REQUIRE(section.size()==1);REQUIRE(section.front().holes.size()==1);
        const double real_area=std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(real_area==Catch::Approx(std::abs(area)*.5).margin(.18));
        ++checked;
    }
    CHECK(checked>=6);
    CHECK(object->sla_drain_holes.front()==*hole);
}

TEST_CASE("SLA matching tapered plugs use the actual insertion-length profile", "[Model][SLA]")
{
    sla::DrainHole taper(Vec3f::Zero(),Vec3f::UnitZ(),3.f,8.f);taper.end_radius=1.f;
    const sla::DrainHole plain(Vec3f(8,0,0),Vec3f::UnitZ(),1.5f,2.f);
    const double factor=std::cos(PI/32.),clearance=.15;
    const auto layout=sla::make_drain_plug_layout({taper,plain},{true,true},clearance,4.,20.,20.,true);
    REQUIRE(layout.has_value());
    REQUIRE(layout->entries.size()==2);
    const auto& entry=layout->entries.front();
    CHECK(entry.hole_index==0);
    CHECK(entry.radius_mm==Catch::Approx(3.*factor-clearance));
    CHECK(entry.tip_radius_mm==Catch::Approx(2.*factor-clearance)); // only half the original taper depth
    CHECK(entry.length_mm==Catch::Approx(4.));
    CHECK(layout->entries[1].tip_radius_mm==Catch::Approx(layout->entries[1].radius_mm));
    REQUIRE(its_num_open_edges(layout->mesh)==0);
    const auto parts=its_split(layout->mesh);
    REQUIRE(parts.size()==2);
    const double polygon_scale=16.*std::sin(2.*PI/32.);
    for(const auto& part:parts) {
        const auto bb=bounding_box(part);
        const auto center=bb.center();
        const auto found=std::find_if(layout->entries.begin(),layout->entries.end(),[&](const auto& e){
            return std::hypot(center.x()-e.x_mm,center.y()-e.y_mm)<1e-4;});
        REQUIRE(found!=layout->entries.end());
        double bottom=0.,top=0.;
        for(const auto& v:part.vertices) {
            const double r=std::hypot(double(v.x())-found->x_mm,double(v.y())-found->y_mm);
            if(std::abs(v.z())<1e-5)bottom=std::max(bottom,r);
            if(std::abs(v.z()-found->length_mm)<1e-5)top=std::max(top,r);
        }
        CHECK(bottom==Catch::Approx(found->radius_mm).margin(1e-5));
        CHECK(top==Catch::Approx(found->tip_radius_mm).margin(1e-5));
        CHECK(its_volume(part)==Catch::Approx(polygon_scale*found->length_mm/3.*
            (found->radius_mm*found->radius_mm+found->radius_mm*found->tip_radius_mm+found->tip_radius_mm*found->tip_radius_mm)).margin(.001));
    }
    const auto conservative=sla::make_drain_plug_layout({taper},{true},clearance,4.,20.,20.,false);
    REQUIRE(conservative.has_value());
    CHECK(conservative->entries.front().radius_mm==Catch::Approx(factor-clearance));
    CHECK(conservative->entries.front().tip_radius_mm==Catch::Approx(factor-clearance));
    const auto full=sla::make_drain_plug_layout({taper},{true},clearance,20.,20.,20.,true);
    REQUIRE(full.has_value());
    CHECK(full->entries.front().length_mm==Catch::Approx(8.));
    CHECK(full->entries.front().tip_radius_mm==Catch::Approx(factor-clearance));
    REQUIRE_FALSE(sla::make_drain_plug_layout({taper},{true},1.,8.,20.,20.,true).has_value());

    Model model;
    auto* object=model.add_object();
    object->add_volume(TriangleMesh(layout->mesh),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());
    REQUIRE(print.objects().size()==1);
    const auto& index=print.objects().front()->get_slice_index();
    REQUIRE(index.size()==8);
    for(size_t i=0;i<index.size();++i) {
        const auto& section=index[i].get_slice(soModel);
        REQUIRE(section.size()==(i<4?2:1));
        const double z=(double(i)+.5)*.5;
        double expected=0.,actual=0.;
        for(const auto& e:layout->entries)if(z<e.length_mm) {
            const double radius=e.radius_mm+(e.tip_radius_mm-e.radius_mm)*z/e.length_mm;
            expected+=polygon_scale*radius*radius;
        }
        for(const auto& poly:section)actual+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(actual==Catch::Approx(expected).margin(.06));
    }
}


TEST_CASE("SLA explicit hole profile edit preserves anchors and axes atomically", "[Model][SLA]")
{
    const auto mesh=make_cube(20,20,20);
    const auto pose=Transform3d::Identity();
    const auto a=sla::drain_hole_from_surface(pose,Vec3d(6,6,20),Vec3d::UnitZ(),4.,4.,0.,0.);
    const auto b=sla::drain_hole_from_surface(pose,Vec3d(14,14,20),Vec3d::UnitZ(),4.,4.,25.,60.);
    REQUIRE(a.has_value());REQUIRE(b.has_value());
    const sla::DrainHoles original{*a,*b};
    const auto edit=sla::edit_drain_hole_profiles(mesh,pose,original,{true,false},6.,2.,8.);
    REQUIRE(edit.has_value());REQUIRE(edit->size()==2);
    const auto& taper=edit->front();
    CHECK(taper.pos==a->pos);CHECK(taper.normal==a->normal);
    CHECK(taper.radius==Catch::Approx(3.));CHECK(taper.end_radius==Catch::Approx(1.));
    CHECK(taper.height==Catch::Approx(8.));CHECK(edit->back()==*b);
    CHECK(original.front()==*a);
    const auto batch=sla::edit_drain_hole_profiles(mesh,pose,original,{true,true},6.,2.,8.);
    REQUIRE(batch.has_value());
    CHECK(batch->back().pos==b->pos);CHECK(batch->back().normal==b->normal);
    CHECK(batch->back().end_radius==Catch::Approx(1.));
    const auto steep=sla::drain_hole_from_surface(pose,Vec3d(14,14,20),Vec3d::UnitZ(),4.,4.,60.,0.);
    REQUIRE(steep.has_value());
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,{*a,*steep},{true,true},6.,2.,2.).has_value());
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,original,{true,false},6.,.4,8.).has_value());
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,original,{true,false},6.,2.,1.).has_value());
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,original,{true,false},6.,8.,8.).has_value());
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,original,{false,false},6.,2.,8.).has_value());
    auto off_surface=original;off_surface.front().pos.z()=16.f;
    CHECK_FALSE(sla::edit_drain_hole_profiles(mesh,pose,off_surface,{true,false},6.,2.,8.).has_value());
    const auto cylinder=sla::edit_drain_hole_profiles(mesh,pose,*edit,{true,true},5.,0.,5.);
    REQUIRE(cylinder.has_value());
    for(size_t i=0;i<cylinder->size();++i) {
        CHECK((*cylinder)[i].pos==original[i].pos);
        CHECK((*cylinder)[i].normal==original[i].normal);
        CHECK((*cylinder)[i].radius==Catch::Approx(2.5));
        CHECK((*cylinder)[i].end_radius==0.f);
        CHECK((*cylinder)[i].height==Catch::Approx(5.));
    }
    const auto closed=taper.to_mesh();
    REQUIRE(its_num_open_edges(closed)==0);
    const double polygon_scale=16.*std::sin(2.*PI/32.);
    CHECK(its_volume(closed)==Catch::Approx(polygon_scale*8./3.*13.).margin(.002));

    // Check the actual normal in a nonuniform mirrored physical instance.
    Transform3d mirrored=Transform3d::Identity();
    mirrored.linear()=Vec3d(-1.4,.7,1.2).asDiagonal();
    mirrored.translation()=Vec3d(40,5,2);
    const auto normal=sla::drain_hole_from_surface(mirrored,mirrored*Vec3d(6,6,20),Vec3d::UnitZ(),4.,4.,0.,0.);
    REQUIRE(normal.has_value());
    const auto mirrored_edit=sla::edit_drain_hole_profiles(mesh,mirrored,{*normal},{true},6.,2.,8.);
    REQUIRE(mirrored_edit.has_value());
    CHECK(mirrored_edit->front().pos==normal->pos);
    CHECK(mirrored_edit->front().normal==normal->normal);
    CHECK(mirrored_edit->front().end_radius==Catch::Approx(1.));

    // Exercise the real native model geometry after editing, not just the
    // annotation. Each layer of the edited bore must follow its true profile.
    Model model;
    auto* object=model.add_object();
    object->add_volume(mesh,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->sla_drain_holes={taper};
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
    print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
    const auto* po=print.objects().front();
    const auto cutters=po->transformed_drainhole_points();
    REQUIRE(cutters.size()==1);
    CHECK(cutters.front().radius==Catch::Approx(3.25));CHECK(cutters.front().height==Catch::Approx(9.));
    CHECK(cutters.front().end_radius==Catch::Approx(1.));
    const auto anchor=po->trafo()*taper.pos.cast<double>();
    size_t checked=0;
    for(const auto& rec:po->get_slice_index()) {
        const double depth=anchor.z()-rec.slice_level();
        if(depth<.1 || depth>7.9)continue;
        const auto& section=rec.get_slice(soModel);
        REQUIRE(section.size()==1);REQUIRE(section.front().holes.size()==1);
        const double r=3.-depth/4.;
        CHECK(std::abs(section.front().holes.front().area())*SCALING_FACTOR*SCALING_FACTOR==
            Catch::Approx(polygon_scale*r*r).margin(.12));
        ++checked;
    }
    CHECK(checked==16);
}


TEST_CASE("SLA support quality markers retain actual geometry provenance and bounds", "[Model][SLA]")
{
    const auto cube=make_cube(20,20,20);
    const sla::IndexedMesh model(cube);
    sla::SupportPoints contacts;
    contacts.emplace_back(Vec3f(0,5,5),.4f,false);
    contacts.emplace_back(Vec3f(-2,10,10),.4f,false);
    contacts.emplace_back(Vec3f(2,10,10),.4f,false);
    const auto quality=sla::assess_support_quality(model,contacts,{},.5);
    REQUIRE(quality.unflagged_contact_markers.size()==1);
    REQUIRE(quality.flagged_contact_markers.size()==2);
    CHECK(quality.unflagged_contact_markers[0].isApprox(contacts[0].pos.cast<double>()));
    CHECK(quality.flagged_contact_markers[0].isApprox(contacts[1].pos.cast<double>()));
    CHECK(quality.flagged_contact_markers[1].isApprox(contacts[2].pos.cast<double>()));
    sla::SupportPoints dense(1001,contacts.front());
    dense.push_back(contacts[1]);
    const auto bounded=sla::assess_support_quality(model,dense,{},.5);
    CHECK(bounded.flagged_contact_markers.size()==1000);
    CHECK(bounded.contacts==1002);
    CHECK(bounded.overlapping_pairs==1001ull*1000ull/2ull);
    CHECK_FALSE(bounded.overlap_scan_limited);

    indexed_triangle_set support;
    support.vertices={Vec3f(-.2f,5,5),Vec3f(.2f,5,5),Vec3f(0,5.2f,5),
        Vec3f(-1,10,10),Vec3f(1,10,10),Vec3f(-1,11,10)};
    support.indices.emplace_back(0,1,2);
    for(size_t i=0;i<1001;++i)support.indices.emplace_back(3,4,5);
    const auto triangles=sla::assess_support_mesh_intersections(model,{contacts.front()},support,.5);
    CHECK_FALSE(triangles.limited);
    CHECK(triangles.near_tip_pairs>0);
    CHECK(triangles.outside_tip_faces==1001);
    REQUIRE(triangles.outside_tip_face_markers.size()==1000);
    const Vec3d centroid=(support.vertices[3].cast<double>()+support.vertices[4].cast<double>()+support.vertices[5].cast<double>())/3.;
    for(const auto& marker:triangles.outside_tip_face_markers)CHECK(marker.isApprox(centroid,1e-8));
    // The displayed sample is the real face center, not a fictitious
    // exact point on the model surface.

    auto nested=make_cube(4,4,4);
    nested.translate(5.f,5.f,5.f);
    const sla::IndexedMesh inner(nested);
    const auto forward=sla::assess_support_containment(model,{},nested.its,0.);
    REQUIRE(forward.support_in_model.outside_tip_vertex_markers.size()==nested.its.vertices.size());
    CHECK(forward.model_in_support.outside_tip_vertex_markers.empty());
    for(size_t i=0;i<nested.its.vertices.size();++i)
        CHECK(forward.support_in_model.outside_tip_vertex_markers[i].isApprox(nested.its.vertices[i].cast<double>()));
    const auto reverse=sla::assess_support_containment(inner,{},cube.its,0.);
    CHECK(reverse.support_in_model.outside_tip_vertex_markers.empty());
    REQUIRE(reverse.model_in_support.outside_tip_vertex_markers.size()==nested.its.vertices.size());
    for(size_t i=0;i<nested.its.vertices.size();++i)
        CHECK(reverse.model_in_support.outside_tip_vertex_markers[i].isApprox(nested.its.vertices[i].cast<double>()));
    auto repeated=nested.its;
    repeated.vertices.insert(repeated.vertices.end(),1001,Vec3f(6,6,6));
    const auto cap=sla::assess_support_containment(model,{},repeated,0.);
    CHECK(cap.support_in_model.outside_tip==repeated.vertices.size());
    CHECK(cap.support_in_model.outside_tip_vertex_markers.size()==1000);
}


TEST_CASE("SLA full mesh plane placement follows shared edges and true triangle surfaces", "[Model][SLA]")
{
    indexed_triangle_set ring;
    ring.vertices={Vec3f(0,0,0),Vec3f(10,0,0),Vec3f(10,10,0),Vec3f(0,10,0),
        Vec3f(3,3,0),Vec3f(7,3,0),Vec3f(7,7,0),Vec3f(3,7,0),
        Vec3f(12,0,0),Vec3f(14,0,0),Vec3f(12,2,0),Vec3f(0,0,2)};
    ring.indices={Vec3i32(0,1,5),Vec3i32(0,5,4),Vec3i32(1,2,6),Vec3i32(1,6,5),
        Vec3i32(2,3,7),Vec3i32(2,7,6),Vec3i32(3,0,4),Vec3i32(3,4,7),
        Vec3i32(8,9,10),Vec3i32(1,0,11)};
    const TriangleMesh mesh(ring);
    const sla::IndexedMesh surface(mesh);
    Transform3d pose=Transform3d::Identity();
    pose.linear()=Vec3d(-1.6,.8,1.2).asDiagonal(); // mirrored nonuniform physical scale
    pose.translation()=Vec3d(40,20,8);
    const auto samples=sla::support_brush_topology_samples(mesh,pose,Vec3d(5,1,0),1.);
    REQUIRE(samples.evaluated);CHECK_FALSE(samples.limited);
    CHECK(samples.connected_faces==8); // never enter the island or perpendicular flap
    REQUIRE(samples.positions.size()>30);
    bool far_side=false;
    sla::SupportPoints contacts;
    const sla::SupportPoint original(Vec3f(5,1,0),.25f,false);
    contacts.push_back(original);
    for(const auto& q:samples.positions) {
        CHECK(q.z()==Catch::Approx(0.).margin(1e-5));
        CHECK(q.x()>=-1e-5);CHECK(q.x()<=10.+1e-5);
        CHECK(q.y()>=-1e-5);CHECK(q.y()<=10.+1e-5);
        CHECK_FALSE((q.x()>3.+1e-5 && q.x()<7.-1e-5 && q.y()>3.+1e-5 && q.y()<7.-1e-5));
        CHECK(surface.squared_distance(q)<1e-8);
        if(q.y()>8.)far_side=true;
        sla::support_brush_add(contacts,q,pose,1.,.25);
    }
    CHECK(far_side);
    CHECK(contacts.front()==original);
    REQUIRE(contacts.size()>30);
    for(size_t i=1;i<contacts.size();++i)for(size_t j=0;j<i;++j)
        CHECK(((pose*contacts[i].pos.cast<double>())-(pose*contacts[j].pos.cast<double>())).norm()>=.9999);
    const auto cap=sla::support_brush_topology_samples(mesh,pose,Vec3d(5,1,0),1.,2);
    CHECK(cap.limited);CHECK(cap.positions.empty());CHECK(cap.connected_faces==8);
    const auto work=sla::support_brush_topology_samples(mesh,pose,Vec3d(5,1,0),1.,2048,1);
    CHECK(work.limited);CHECK(work.positions.empty());
    const auto off=sla::support_brush_topology_samples(mesh,pose,Vec3d(5,1,3),1.);
    CHECK_FALSE(off.evaluated);CHECK(off.positions.empty());
}


// A real two-facet roof, with a sharp vertical wall and a detached island.
// The new mode must bend across the smooth ridge but not jump to either.
TEST_CASE("SLA curved topology fill follows smooth manifold faces without crossing creases", "[Model][SLA]")
{
    indexed_triangle_set roof;
    roof.vertices={Vec3f(0,0,10),Vec3f(5,0,11.25),Vec3f(10,0,10),
        Vec3f(0,10,10),Vec3f(5,10,11.25),Vec3f(10,10,10),
        Vec3f(10,0,0),Vec3f(10,10,0),
        Vec3f(12,0,10),Vec3f(14,0,10),Vec3f(12,2,10)};
    roof.indices={Vec3i32(0,1,4),Vec3i32(0,4,3),Vec3i32(1,2,5),Vec3i32(1,5,4),
        Vec3i32(2,6,7),Vec3i32(2,7,5),Vec3i32(8,9,10)};
    const TriangleMesh mesh(roof);
    const sla::IndexedMesh surface(mesh);
    Transform3d pose=Transform3d::Identity();
    pose.linear()=Vec3d(-1.2,.9,1.).asDiagonal();
    pose.translation()=Vec3d(30,20,3);
    const Vec3d seed(2,5,10.5);
    const auto plane=sla::support_brush_topology_samples(mesh,pose,seed,1.);
    REQUIRE(plane.evaluated);CHECK(plane.connected_faces==2);
    const auto curved=sla::support_brush_topology_samples(mesh,pose,seed,1.,2048,200000,true);
    REQUIRE(curved.evaluated);CHECK_FALSE(curved.limited);CHECK(curved.connected_faces==4);
    REQUIRE(curved.positions.size()>plane.positions.size());
    bool left=false,right=false;
    sla::SupportPoints contacts{sla::SupportPoint(seed.cast<float>(),.25f,false)};
    const auto original=contacts.front();
    for(const auto& q:curved.positions) {
        CHECK(surface.squared_distance(q)<1.e-8);
        CHECK(q.x()>=-1.e-5);CHECK(q.x()<=10.+1.e-5);
        CHECK(q.y()>=-1.e-5);CHECK(q.y()<=10.+1.e-5);
        CHECK(q.z()==Catch::Approx(11.25-.25*std::abs(q.x()-5.)).margin(1.e-5));
        if(q.x()<3.)left=true;
        if(q.x()>7.)right=true;
        sla::support_brush_add(contacts,q,pose,1.,.25);
    }
    CHECK(left);CHECK(right);CHECK(contacts.front()==original);
    REQUIRE(contacts.size()>30);
    for(size_t i=1;i<contacts.size();++i)for(size_t j=0;j<i;++j)
        CHECK(((pose*contacts[i].pos.cast<double>())-(pose*contacts[j].pos.cast<double>())).norm()>=.9999);
    const auto limited=sla::support_brush_topology_samples(mesh,pose,seed,1.,2,200000,true);
    CHECK(limited.limited);CHECK(limited.positions.empty());CHECK(limited.connected_faces==4);
    const auto work=sla::support_brush_topology_samples(mesh,pose,seed,1.,2048,1,true);
    CHECK(work.limited);CHECK(work.positions.empty());
    // Third face incident on the ridge creates a nonmanifold boundary.
    roof.vertices.push_back(Vec3f(5,5,14));
    roof.indices.push_back(Vec3i32(1,4,11));
    const auto branch=sla::support_brush_topology_samples(TriangleMesh(roof),pose,seed,1.,2048,200000,true);
    REQUIRE(branch.evaluated);CHECK(branch.connected_faces==2);
    for(const auto& q:branch.positions)CHECK(q.x()<=5.+1.e-5);

    // A smoothly connected chain of 25-degree turns stops at 50 degrees
    // from the seed, even though the final 75-degree facet is locally smooth.
    indexed_triangle_set strip;
    double x=0.,z=0.;
    for(int i=0;i<=4;++i) {
        strip.vertices.emplace_back(float(x),0.f,float(z));
        strip.vertices.emplace_back(float(x),6.f,float(z));
        if(i<4){const double a=i*25.*PI/180.;x+=5.*std::cos(a);z+=5.*std::sin(a);}
    }
    for(int i=0;i<4;++i) {
        const int a=2*i,b=a+2;
        strip.indices.emplace_back(a,b,b+1);strip.indices.emplace_back(a,b+1,a+1);
    }
    const auto bounded=sla::support_brush_topology_samples(TriangleMesh(strip),Transform3d::Identity(),
        Vec3d(2,3,0),1.,2048,200000,true);
    REQUIRE(bounded.evaluated);CHECK_FALSE(bounded.limited);CHECK(bounded.connected_faces==6);
    const double end_x=5.+5.*std::cos(25.*PI/180.)+5.*std::cos(50.*PI/180.);
    bool reached_third=false;
    for(const auto& q:bounded.positions){CHECK(q.x()<=end_x+1.e-5);if(q.x()>10.)reached_third=true;}
    CHECK(reached_third);
}



TEST_CASE("SL1 strict archive inspection preserves original gray exposure bytes and rejects damaged stacks","[Model][SLA]")
{
    const std::string config="jobDir = job\nnumFast = 3\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 3\nexpTimeFirst = 20\n";
    const std::string profile="display_pixels_x = 2\ndisplay_pixels_y = 3\ndisplay_width = 20\ndisplay_height = 30\n"
        "display_orientation = portrait\ndisplay_mirror_x = 1\ndisplay_mirror_y = 0\n"
        "layer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 3\ninitial_exposure_time = 20\n";
    const std::array<std::array<uint8_t,6>,4> pixels={{{0,32,255,0,127,255},
        {255,0,0,128,0,255},{0,0,0,0,0,0},{64,128,192,255,0,255}}};
    std::vector<std::vector<uint8_t>> encoded;
    for(const auto& row:pixels) {
        const auto img=sla::PNGRasterEncoder{}(row.data(),3,2,1);
        REQUIRE(img.size()>0);
        const auto* ptr=static_cast<const uint8_t*>(img.data());
        encoded.emplace_back(ptr,ptr+img.size());
    }
    auto write=[&](const std::string& path,const std::vector<int>& order,
        const std::vector<std::vector<uint8_t>>& images,const std::string& metadata,
        bool duplicate=false) {
        Zipper zip(path,Zipper::NO_COMPRESSION);
        zip.add_entry("config.ini");zip<<config;
        zip.add_entry("prusaslicer.ini");zip<<metadata;
        for(int i:order) {
            const std::string name="job0000"+std::to_string(i)+".png";
            zip.add_entry(name,images[size_t(i)].data(),images[size_t(i)].size());
        }
        if(duplicate)zip.add_entry("JOB00000.PNG",images.front().data(),images.front().size());
        // A thumbnail must never be interpreted as an exposure layer.
        zip.add_entry("thumbnail/thumbnail3x2.png",encoded[0].data(),encoded[0].size());
        zip.finalize();
    };
    ScopedTemporaryFile good(".sl1");write(good.string(),{2,0,3,1},encoded,profile);
    size_t visited=0;
    const auto inspected=inspect_sl1_archive(good.string(),{},[&](size_t layer,const std::vector<uint8_t>& bytes) {
        REQUIRE(layer==visited++);CHECK(bytes==encoded[layer]);
        png::ImageGreyscale decoded{};
        REQUIRE(png::decode_png(png::ReadBuf{bytes.data(),bytes.size()},decoded));
        CHECK(std::equal(pixels[layer].begin(),pixels[layer].end(),decoded.buf.begin()));
    });
    CHECK(visited==4);CHECK(inspected.checked_layers==4);CHECK(inspected.expected_layers==4);
    CHECK(inspected.width==3);CHECK(inspected.height==2);CHECK(inspected.portrait);
    CHECK(inspected.mirror_x);CHECK_FALSE(inspected.mirror_y);
    CHECK(inspected.layer_height==Catch::Approx(.05));
    CHECK(inspected.exposure_seconds==Catch::Approx(3.));
    CHECK(inspected.initial_exposure_seconds==Catch::Approx(20.));
    CHECK(inspected.white_pixels==6);CHECK(inspected.gray_pixels==6);CHECK(inspected.black_pixels==12);
    REQUIRE(inspected.layers.size()==4);
    CHECK(inspected.layers[2].black_pixels==6);CHECK(inspected.layers[2].white_pixels==0);
    for(size_t i=0;i<4;++i) {
        const auto original=read_sl1_original_layer(good.string(),inspected,i);
        CHECK(original.encoded==encoded[i]);CHECK(original.width==3);CHECK(original.height==2);
        CHECK(original.pixels==std::vector<uint8_t>(pixels[i].begin(),pixels[i].end()));
    }
    ScopedTemporaryFile saved(".png");
    REQUIRE_NOTHROW(save_sl1_original_layer(good.string(),inspected,1,saved.string()));
    auto read_saved=[&](){
        std::ifstream in(std::filesystem::u8path(saved.string()),std::ios::binary);
        REQUIRE(bool(in));
        return std::vector<uint8_t>(std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>());
    };
    CHECK(read_saved()==encoded[1]);
    CHECK_THROWS_AS(save_sl1_original_layer(good.string(),inspected,0,saved.string()),FileIOError);
    CHECK(read_saved()==encoded[1]);
    CHECK_THROWS_AS(read_sl1_original_layer(good.string(),inspected,4),FileIOError);
    auto read_file=[&](const std::string& path){
        std::ifstream in(std::filesystem::u8path(path),std::ios::binary);
        REQUIRE(bool(in));return std::vector<uint8_t>(std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>());
    };
    // Verify the complete original archive, not just re-encoded layer images.
    // The fixture contains shuffled ZIP order and an extra thumbnail entry.
    const auto original_zip=read_file(good.string());
    ScopedTemporaryFile copied(".sl1");
    int last_progress=-1;
    REQUIRE(copy_original_sl1_archive(good.string(),inspected,copied.string(),[&](int percent){
        CHECK(percent>=last_progress);last_progress=percent;return true;
    }));
    CHECK(last_progress==100);
    CHECK(read_file(copied.string())==original_zip);
    const auto checked_copy=inspect_sl1_archive(copied.string());
    CHECK(checked_copy.checked_layers==4);CHECK(checked_copy.gray_pixels==6);
    CHECK_THROWS_AS(copy_original_sl1_archive(good.string(),inspected,copied.string()),FileIOError);
    CHECK_THROWS_AS(copy_original_sl1_archive(good.string(),inspected,good.string()),FileIOError);
    CHECK(read_file(copied.string())==original_zip);CHECK(read_file(good.string())==original_zip);
    ScopedTemporaryFile canceled_copy(".sl1");
    CHECK_FALSE(copy_original_sl1_archive(good.string(),inspected,canceled_copy.string(),[](int percent){return percent<50;}));
    CHECK_FALSE(boost::filesystem::exists(canceled_copy.path()));
    ScopedTemporaryFile canceled_commit(".sl1");
    CHECK_FALSE(copy_original_sl1_archive(good.string(),inspected,canceled_commit.string(),[](int percent){return percent<100;}));
    CHECK_FALSE(boost::filesystem::exists(canceled_commit.path()));
    size_t canceled_visited=0;
    const auto canceled=inspect_sl1_archive(good.string(),[](size_t i,size_t){return i<1;},
        [&](size_t,const std::vector<uint8_t>&){++canceled_visited;});
    CHECK(canceled.canceled);CHECK(canceled.checked_layers==1);CHECK(canceled_visited==1);
    CHECK_THROWS_AS(read_sl1_original_layer(good.string(),canceled,0),FileIOError);
    ScopedTemporaryFile not_checked(".sl1");
    CHECK_THROWS_AS(copy_original_sl1_archive(good.string(),canceled,not_checked.string()),FileIOError);
    CHECK_FALSE(boost::filesystem::exists(not_checked.path()));
    ScopedTemporaryFile missing(".sl1");write(missing.string(),{0,2,3},encoded,profile);
    CHECK_THROWS_AS(inspect_sl1_archive(missing.string()),FileIOError);
    ScopedTemporaryFile last(".sl1");write(last.string(),{0,1,2},encoded,profile);
    CHECK_THROWS_AS(inspect_sl1_archive(last.string()),FileIOError);
    ScopedTemporaryFile duplicate(".sl1");write(duplicate.string(),{0,1,2,3},encoded,profile,true);
    CHECK_THROWS_AS(inspect_sl1_archive(duplicate.string()),FileIOError);
    auto damaged=encoded;damaged[2].back()^=0xff; // corrupt IEND CRC, not just header
    ScopedTemporaryFile corrupt(".sl1");write(corrupt.string(),{0,1,2,3},damaged,profile);
    CHECK_THROWS_AS(inspect_sl1_archive(corrupt.string()),FileIOError);
    auto undecodable=encoded;undecodable[2][0]=0;
    ScopedTemporaryFile undecodable_file(".sl1");write(undecodable_file.string(),{0,1,2,3},undecodable,profile);
    indexed_triangle_set reconstructed;
    DynamicPrintConfig imported_profile;
    CHECK_THROWS_AS(import_sla_archive(undecodable_file.string(),Vec2i32(2,2),reconstructed,imported_profile),FileIOError);
    CHECK(reconstructed.indices.empty());
    auto wrong=encoded;
    const uint8_t incorrect[8]={0,32,255,0,0,127,255,0};
    const auto img=sla::PNGRasterEncoder{}(incorrect,4,2,1);
    REQUIRE(img.size()>0);
    const auto* ptr=static_cast<const uint8_t*>(img.data());
    wrong[1].assign(ptr,ptr+img.size());
    ScopedTemporaryFile dimensions(".sl1");write(dimensions.string(),{0,1,2,3},wrong,profile);
    CHECK_THROWS_AS(inspect_sl1_archive(dimensions.string()),FileIOError);
    auto metadata=profile;
    metadata.replace(metadata.find("exposure_time = 3"),17,"exposure_time = 4");
    ScopedTemporaryFile inconsistent(".sl1");write(inconsistent.string(),{0,1,2,3},encoded,metadata);
    CHECK_THROWS_AS(inspect_sl1_archive(inconsistent.string()),FileIOError);
    {
        std::ofstream change(std::filesystem::u8path(good.string()),std::ios::binary|std::ios::app);
        REQUIRE(bool(change));change.put('x');
    }
    CHECK_THROWS_AS(read_sl1_original_layer(good.string(),inspected,1),FileIOError);
    ScopedTemporaryFile stale(".png");
    CHECK_THROWS_AS(save_sl1_original_layer(good.string(),inspected,1,stale.string()),FileIOError);
    CHECK_FALSE(boost::filesystem::exists(stale.path()));
    ScopedTemporaryFile stale_copy(".sl1");
    CHECK_THROWS_AS(copy_original_sl1_archive(good.string(),inspected,stale_copy.string()),FileIOError);
    CHECK_FALSE(boost::filesystem::exists(stale_copy.path()));
    CHECK(read_file(copied.string())==original_zip);
}


TEST_CASE("SLA generic platform matches the LCD and off-screen geometry cannot produce black jobs","[Model][SLA]")
{
    PresetBundle bundle;
    const auto& generic=bundle.printers.default_preset(1).config;
    const auto* area=generic.option<ConfigOptionPoints>("printable_area");
    REQUIRE(area);REQUIRE(area->values.size()==4);
    const double w=generic.opt_float("display_width"),h=generic.opt_float("display_height");
    CHECK(area->values[0].isApprox(Vec2d(0,0)));
    CHECK(area->values[1].isApprox(Vec2d(w,0)));
    CHECK(area->values[2].isApprox(Vec2d(w,h)));
    CHECK(area->values[3].isApprox(Vec2d(0,h)));
    Model model;
    auto* object=model.add_object();
    object->add_volume(make_cube(10,10,2),ModelVolumeType::MODEL_PART,false);
    auto* instance=object->add_instance();
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=120.;options.display_height.value=68.;
    options.display_pixels_x.value=480;options.display_pixels_y.value=136;
    options.display_orientation.value=sladoPortrait;
    options.display_mirror_x.value=true;options.display_mirror_y.value=false;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    // Reproduce the old generic profile inheriting the 200 x 200 FFF bed
    // while the actual LCD is 120 x 68.
    options.printable_area.values={Vec2d(0,0),Vec2d(200,0),Vec2d(200,200),Vec2d(0,200)};
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&] {
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams{});
        print.process();
    };
    SECTION("Entire model outside the physical LCD") {
        instance->set_offset(Vec3d(100,100,0));
        CHECK_THROWS_AS(process(),SlicingError);
        print.finalize();
        CHECK_FALSE(print.exposure_stack_ready());
        ScopedTemporaryFile rejected(".sl1");
        CHECK_THROWS_AS(archive.export_print(rejected.string(),print),SlicingError);
        CHECK_FALSE(boost::filesystem::exists(rejected.path()));
    }
    SECTION("A partly outside model is not silently clipped") {
        instance->set_offset(Vec3d(30,64,0));
        CHECK_THROWS_AS(process(),SlicingError);
        print.finalize();
        CHECK_FALSE(print.exposure_stack_ready());
    }
    SECTION("A model placed on the real LCD produces physical exposure") {
        instance->set_offset(Vec3d(30,25,0));
        REQUIRE_NOTHROW(process());print.finalize();
        REQUIRE(print.exposure_stack_ready());
        const auto first=print.exposure_layer(0);
        png::ImageGreyscale image{};
        REQUIRE(png::decode_png(png::ReadBuf{first.data(),first.size()},image));
        CHECK(image.cols==136);CHECK(image.rows==480);
        CHECK(std::any_of(image.buf.begin(),image.buf.end(),[](uint8_t v){return v==255;}));
        CHECK(std::any_of(image.buf.begin(),image.buf.end(),[](uint8_t v){return v==0;}));
        REQUIRE_FALSE(print.print_layers().front().transformed_slices().empty());
        const auto box=print.print_layers().front().transformed_slices().front().contour.bounding_box();
        size_t min_x=image.cols,min_y=image.rows,max_x=0,max_y=0;
        for(size_t y=0;y<image.rows;++y)for(size_t x=0;x<image.cols;++x)if(image.get(y,x)) {
            min_x=std::min(min_x,x);max_x=std::max(max_x,x);
            min_y=std::min(min_y,y);max_y=std::max(max_y,y);
        }
        // The portrait orientation swaps physical X/Y, then mirror_y
        // (true for user mirror_y=false) flips the raster rows. Distinct
        // pixel pitches ensure the original wrong axis-pitch mapping fails.
        CHECK(double(min_x)==Catch::Approx(unscaled<double>(box.min.y())*136./68.).margin(2.));
        CHECK(double(max_x+1)==Catch::Approx(unscaled<double>(box.max.y())*136./68.).margin(2.));
        CHECK(double(min_y)==Catch::Approx(480.-unscaled<double>(box.max.x())*480./120.).margin(2.));
        CHECK(double(max_y+1)==Catch::Approx(480.-unscaled<double>(box.min.x())*480./120.).margin(2.));
    }
}


TEST_CASE("SLA selected plate preserves world geometry but exports local LCD exposures only","[Model][SLA]")
{
    Model model;
    auto* first=model.add_object();
    first->add_volume(make_cube(10,10,2),ModelVolumeType::MODEL_PART,false);
    auto* first_instance=first->add_instance();
    first_instance->set_offset(Vec3d(25,25,0));
    auto* second=model.add_object();
    second->add_volume(make_cube(10,10,2),ModelVolumeType::MODEL_PART,false);
    auto* second_instance=second->add_instance();
    second_instance->set_offset(Vec3d(175,25,0));
    const auto id1=first_instance->id(),id2=second_instance->id();
    const auto origin2=Point::new_scale(150.,0.);
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;
    options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto apply=[&]{
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams{});
    };
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{id1}));
    apply();REQUIRE_NOTHROW(print.process());print.finalize();
    REQUIRE(print.exposure_stack_ready());
    REQUIRE(print.get_print_object_by_model_object_id(first->id())!=nullptr);
    CHECK(print.get_print_object_by_model_object_id(second->id())==nullptr);
    const auto count=print.print_layers().size();
    REQUIRE(count>0);
    std::vector<std::vector<uint8_t>> pixels;
    for(size_t i=0;i<count;++i) {
        const auto original=print.exposure_layer(i);
        REQUIRE(original.size()>0);
        const auto* bytes=static_cast<const uint8_t*>(original.data());
        pixels.emplace_back(bytes,bytes+original.size());
    }
    REQUIRE(print.set_plate_context(origin2,std::vector<ObjectID>{id2}));
    CHECK_FALSE(print.exposure_stack_ready());
    apply();REQUIRE_NOTHROW(print.process());print.finalize();
    REQUIRE(print.exposure_stack_ready());
    CHECK(print.plate_origin()==origin2);
    CHECK(print.get_print_object_by_model_object_id(first->id())==nullptr);
    REQUIRE(print.get_print_object_by_model_object_id(second->id())!=nullptr);
    REQUIRE(print.print_layers().size()==count);
    // The preview polygons remain in the shared scene's world frame.
    const auto& polys=print.print_layers().front().transformed_slices();
    REQUIRE_FALSE(polys.empty());
    CHECK(unscaled<double>(polys.front().contour.bounding_box().min.x())>150.);
    // The physically identical object on the next plate produces the
    // same original encoded LCD images, not blank off-screen images.
    for(size_t i=0;i<count;++i) {
        const auto actual=print.exposure_layer(i);
        REQUIRE(actual.size()==pixels[i].size());
        CHECK(std::equal(pixels[i].begin(),pixels[i].end(),static_cast<const uint8_t*>(actual.data())));
    }
    CHECK(first_instance->get_offset().isApprox(Vec3d(25,25,0)));
    CHECK(second_instance->get_offset().isApprox(Vec3d(175,25,0)));
    REQUIRE(print.set_plate_context(origin2,std::vector<ObjectID>{}));
    apply();
    CHECK(print.empty());
    CHECK_FALSE(print.exposure_stack_ready());
    CHECK(print.exposure_layer(0).size()==0);
}


TEST_CASE("SLA precise support contact translation is atomic on real print mesh", "[Model][SLA]")
{
    indexed_triangle_set plane;
    plane.vertices={Vec3f(0,0,0),Vec3f(10,0,0),Vec3f(10,10,0),Vec3f(0,10,0),
                    Vec3f(0,0,1),Vec3f(10,0,1),Vec3f(10,10,1),Vec3f(0,10,1)};
    plane.indices={Vec3i32(0,1,2),Vec3i32(0,2,3),Vec3i32(4,6,5),Vec3i32(4,7,6)};
    Transform3d pose=Transform3d::Identity();
    pose.linear()=Vec3d(2.,.5,1.).asDiagonal();
    pose.translation()=Vec3d(20.,30.,10.);
    for(auto& v:plane.vertices)v=(pose*v.cast<double>()).cast<float>();
    const sla::IndexedMesh mesh(plane);
    const sla::SupportPoints points{
        sla::SupportPoint(Vec3f(2,2,0),.3f,false),
        sla::SupportPoint(Vec3f(6,2,0),.4f,true),
        sla::SupportPoint(Vec3f(8,8,0),.5f,false)};
    auto moved=sla::translate_support_contacts(mesh,points,{0,1},pose,Vec3d(1.,.5,.1));
    REQUIRE(moved);
    REQUIRE(moved->size()==3);
    CHECK((*moved)[2]==points[2]);
    for(size_t i:{size_t(0),size_t(1)}) {
        const Vec3d actual=pose*(*moved)[i].pos.cast<double>();
        const Vec3d expected=pose*points[i].pos.cast<double>()+Vec3d(1.,.5,0.);
        CHECK(actual.isApprox(expected,1e-6));
        CHECK(mesh.squared_distance(actual)<1e-8);
        auto restored=(*moved)[i];restored.pos=points[i].pos;
        CHECK(restored==points[i]);
    }
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{0,1},pose,Vec3d(2.,0.,.4)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{0,1},pose,Vec3d(0.,0.,1.)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{0},pose,Vec3d(8.,0.,0.)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{0,1},pose,Vec3d(12.,0.,0.)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{1,1},pose,Vec3d(1.,0.,0.)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{5},pose,Vec3d(1.,0.,0.)));
    CHECK_FALSE(sla::translate_support_contacts(mesh,points,{0},pose,Vec3d::Zero()));
    const Vec3d center=(pose*points[0].pos.cast<double>()+pose*points[1].pos.cast<double>())*.5;
    const Eigen::AngleAxisd rotation(10.*std::acos(-1.)/180.,Vec3d::UnitZ());
    auto transformed=sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),10.,Vec3d::UnitZ(),1.1);
    REQUIRE(transformed);CHECK((*transformed)[2]==points[2]);
    for(size_t i:{size_t(0),size_t(1)}) {
        const Vec3d expected=center+rotation*(1.1*(pose*points[i].pos.cast<double>()-center));
        const Vec3d actual=pose*(*transformed)[i].pos.cast<double>();
        CHECK(actual.isApprox(expected,1e-6));CHECK(mesh.squared_distance(actual)<1e-8);
        auto restored=(*transformed)[i];restored.pos=points[i].pos;CHECK(restored==points[i]);
    }
    CHECK((pose*(*transformed)[0].pos.cast<double>()-pose*(*transformed)[1].pos.cast<double>()).norm()==Catch::Approx(8.8).margin(1e-5));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),90.,Vec3d::UnitZ(),1.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),90.,Vec3d::UnitY(),1.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),0.,Vec3d::UnitZ(),4.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0},pose,Vec3d::Zero(),15.,Vec3d::UnitZ(),1.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),15.,Vec3d::Zero(),1.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),181.,Vec3d::UnitZ(),1.));
    CHECK_FALSE(sla::transform_support_contacts(mesh,points,{0,1},pose,Vec3d::Zero(),0.,Vec3d::UnitZ(),.1));
}


TEST_CASE("SLA facet-plane measurement reports angle and only true parallel separation", "[Model][SLA]")
{
    using Measure::sla_plane_pair;
    const Vec3d a(2,3,4), b(5,1,12);
    const auto parallel=sla_plane_pair(a,Vec3d(0,0,2),b,Vec3d(0,0,4));
    REQUIRE(parallel);REQUIRE(parallel->parallel_gap_mm);
    CHECK(parallel->plane_angle_degrees==Catch::Approx(0.));
    CHECK(parallel->normal_angle_degrees==Catch::Approx(0.));
    CHECK(*parallel->parallel_gap_mm==Catch::Approx(8.));
    const auto opposite=sla_plane_pair(a,Vec3d::UnitZ(),b,-Vec3d::UnitZ());
    REQUIRE(opposite);REQUIRE(opposite->parallel_gap_mm);
    CHECK(opposite->plane_angle_degrees==Catch::Approx(0.));
    CHECK(opposite->normal_angle_degrees==Catch::Approx(180.));
    CHECK(*opposite->parallel_gap_mm==Catch::Approx(8.));
    const auto upright=sla_plane_pair(a,Vec3d::UnitZ(),b,Vec3d::UnitX());
    REQUIRE(upright);CHECK_FALSE(upright->parallel_gap_mm);
    CHECK(upright->plane_angle_degrees==Catch::Approx(90.));
    CHECK(upright->normal_angle_degrees==Catch::Approx(90.));
    const auto obtuse=sla_plane_pair(a,Vec3d::UnitZ(),b,Vec3d(1,0,-1));
    REQUIRE(obtuse);CHECK_FALSE(obtuse->parallel_gap_mm);
    CHECK(obtuse->plane_angle_degrees==Catch::Approx(45.));
    CHECK(obtuse->normal_angle_degrees==Catch::Approx(135.));
    const auto almost=sla_plane_pair(a,Vec3d::UnitZ(),b,Vec3d(.001,0,1));
    REQUIRE(almost);CHECK_FALSE(almost->parallel_gap_mm);
    const auto coplanar=sla_plane_pair(a,Vec3d(1,2,0),a+Vec3d(-2,1,4),Vec3d(-3,-6,0));
    REQUIRE(coplanar);REQUIRE(coplanar->parallel_gap_mm);
    CHECK(*coplanar->parallel_gap_mm==Catch::Approx(0.).margin(1e-9));
    CHECK_FALSE(sla_plane_pair(a,Vec3d::Zero(),b,Vec3d::UnitZ()));
    CHECK_FALSE(sla_plane_pair(a,Vec3d::UnitZ(),Vec3d(std::numeric_limits<double>::quiet_NaN(),0,0),Vec3d::UnitX()));
}


TEST_CASE("SLA circular boundary is measured from the full connected real mesh loop", "[Model][SLA]")
{
    indexed_triangle_set annulus;
    constexpr int count=64;
    for(double r:{5.,2.})for(int i=0;i<count;++i) {
        const double theta=2.*std::acos(-1.)*i/count;
        annulus.vertices.emplace_back(float(r*std::cos(theta)),float(r*std::sin(theta)),0.f);
    }
    for(int i=0;i<count;++i) {
        const int j=(i+1)%count;
        annulus.indices.emplace_back(i,j,count+j);annulus.indices.emplace_back(i,count+j,count+i);
    }
    Transform3d world=Transform3d::Identity();
    world.linear()=Eigen::AngleAxisd(.6,Vec3d(1,2,3).normalized()).toRotationMatrix()*2.;
    world.translation()=Vec3d(20,30,5);
    const Vec3d normal=(world.linear()*Vec3d::UnitZ()).normalized();
    const auto outer=Measure::sla_circular_boundary(annulus,world,world*Vec3d(4.8,.1,0),normal);
    REQUIRE(outer);CHECK(outer->radius==Catch::Approx(10.).margin(.0001));
    CHECK(outer->center.isApprox(world.translation(),1e-7));
    CHECK(outer->boundary.size()==count);CHECK(outer->max_radial_error<.0001);
    for(const auto& p:outer->boundary)CHECK((p-outer->center).norm()==Catch::Approx(10.).margin(.0001));
    const auto inner=Measure::sla_circular_boundary(annulus,world,world*Vec3d(2.15,.1,0),normal);
    REQUIRE(inner);CHECK(inner->radius==Catch::Approx(4.).margin(.0001));CHECK(inner->boundary.size()==count);
    CHECK_FALSE(Measure::sla_circular_boundary(annulus,world,world*Vec3d(3.5,0,0),normal));
    CHECK_FALSE(Measure::sla_circular_boundary(annulus,world,world*Vec3d(0,0,0),normal));
    CHECK_FALSE(Measure::sla_circular_boundary(annulus,world,world*Vec3d(4.8,0,1),normal));
    Transform3d nonuniform=Transform3d::Identity();nonuniform.linear()=Vec3d(2,1,1).asDiagonal();
    CHECK_FALSE(Measure::sla_circular_boundary(annulus,nonuniform,nonuniform*Vec3d(4.8,.1,0),Vec3d::UnitZ()));
    auto open=annulus;open.indices.erase(open.indices.begin(),open.indices.begin()+4);
    CHECK_FALSE(Measure::sla_circular_boundary(open,world,world*Vec3d(-4.8,.1,0),normal));
    indexed_triangle_set square;square.vertices={Vec3f(0,0,0),Vec3f(10,0,0),Vec3f(10,10,0),Vec3f(0,10,0)};
    square.indices={Vec3i32(0,1,2),Vec3i32(0,2,3)};
    CHECK_FALSE(Measure::sla_circular_boundary(square,Transform3d::Identity(),Vec3d(9.9,5,0),Vec3d::UnitZ()));
}


TEST_CASE("SLA cross-instance component screening checks exact model support and pad geometry", "[Model][SLA]")
{
    std::vector<SLAGeometryComponents> instances(3);
    instances[0].model=make_cube(10,10,10);
    instances[0].supports=make_cube(2,2,2); // overlap with own model is expected/excluded
    instances[0].pad=make_cube(2,2,1);
    instances[1].model=make_cube(5,5,5);instances[1].model.translate(30.f,0.f,0.f);
    instances[1].pad=make_cube(5,5,5);instances[1].pad.translate(8.f,2.f,2.f);
    instances[2].model=make_cube(3,3,3);instances[2].model.translate(60.f,0.f,0.f);
    const auto result=review_sla_component_collisions(instances);
    CHECK_FALSE(result.limited);CHECK(result.instances==3);CHECK(result.model_components==3);
    CHECK(result.support_components==1);CHECK(result.pad_components==2);
    CHECK(result.component_pairs==11); // 3*2 + 3*1 + 2*1
    CHECK(result.checked_pairs==1);CHECK(result.broadphase_rejected==10);
    REQUIRE(result.findings.size()==1);
    CHECK(result.findings[0].first_instance==0);CHECK(result.findings[0].second_instance==1);
    CHECK(result.findings[0].first_component==0);CHECK(result.findings[0].second_component==2);
    CHECK(result.surface_pairs>0);CHECK(result.inside_vertices>0);
    CHECK(result.suspect_component_pairs==1);
    const auto limited=review_sla_component_collisions(instances,0,0);
    CHECK(limited.limited);CHECK(limited.checked_pairs==0);
    instances[1].pad.translate(80.f,0.f,0.f);
    const auto clear=review_sla_component_collisions(instances);
    CHECK_FALSE(clear.limited);CHECK(clear.checked_pairs==0);CHECK(clear.broadphase_rejected==11);
    CHECK(clear.findings.empty());
}

TEST_CASE("SLA completed native plate reports actual aligned overlapping instances and excludes other plates", "[Model][SLA]")
{
    Model model;
    auto* first=model.add_object();first->name="First model";
    first->add_volume(make_cube(10,10,4),ModelVolumeType::MODEL_PART,false);
    auto* ia=first->add_instance();ia->set_offset(Vec3d(25,25,0));
    auto* second=model.add_object();second->name="Second model";
    second->add_volume(make_cube(10,10,4),ModelVolumeType::MODEL_PART,false);
    auto* ib=second->add_instance();ib->set_offset(Vec3d(30,27,0));
    auto* other=model.add_object();other->name="Other plate";
    other->add_volume(make_cube(10,10,4),ModelVolumeType::MODEL_PART,false);
    auto* ic=other->add_instance();ic->set_offset(Vec3d(175,25,0));
    SLAFullPrintConfig options;
    options.printer_technology.value=ptSLA;options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{ia->id(),ib->id()}));
    auto process=[&]{
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
        REQUIRE(print.exposure_stack_ready());
    };
    process();
    const auto hit=print.plate_collision_report();
    CHECK_FALSE(hit.limited);CHECK(hit.instances==2);CHECK(hit.model_components==2);
    CHECK(hit.component_pairs==1);CHECK(hit.checked_pairs==1);CHECK(hit.surface_pairs>0);CHECK(hit.suspect_component_pairs==1);
    REQUIRE(hit.labels.size()==2);
    CHECK(std::none_of(hit.labels.begin(),hit.labels.end(),[](const std::string& name){return name.find("Other plate")!=std::string::npos;}));
    const auto exact_components=print.plate_exact_components();
    REQUIRE(exact_components.size()==2);
    CHECK(exact_components[0].kind==0);CHECK(exact_components[1].kind==0);
    const auto exact=print.plate_exact_overlap(0,1);
    REQUIRE(exact.valid);CHECK_FALSE(exact.empty);CHECK_FALSE(exact.limited);
    CHECK(exact.first_volume_mm3==Catch::Approx(400.).margin(.02));
    CHECK(exact.second_volume_mm3==Catch::Approx(400.).margin(.02));
    CHECK(exact.overlap_volume_mm3==Catch::Approx(160.).margin(.02));
    CHECK_FALSE(print.plate_exact_overlap(0,0).valid);CHECK_FALSE(print.plate_exact_overlap(0,2).valid);
    const auto batch=print.plate_exact_collision_report();
    CHECK_FALSE(batch.limited);CHECK(batch.components==2);CHECK(batch.cross_instance_pairs==1);
    CHECK(batch.separated_pairs==0);CHECK(batch.exact_attempts==1);CHECK(batch.positive_pairs==1);
    CHECK(batch.zero_pairs==0);CHECK(batch.unverified_pairs==0);CHECK(batch.unchecked_pairs==0);
    REQUIRE(batch.findings.size()==1);CHECK(batch.findings[0].verified);
    CHECK(batch.findings[0].overlap_volume_mm3==Catch::Approx(160.).margin(.02));
    const auto overlap=print.plate_overlap_report();
    CHECK_FALSE(overlap.limited);CHECK_FALSE(overlap.invalid);
    REQUIRE(overlap.affected_layers>0);CHECK(overlap.checked_layers==print.print_layers().size());
    CHECK(overlap.peak_area_mm2==Catch::Approx(40.).margin(.02));
    double thickness=0.;
    for(const auto& f:overlap.findings) {
        CHECK(f.area_mm2==Catch::Approx(40.).margin(.02));CHECK(f.pairs==1);
        thickness+=print.print_layers().at(f.layer).slices().front().get().layer_height();
    }
    CHECK(overlap.overlap_volume_mm3==Catch::Approx(40.*thickness).margin(.1));
    CHECK(print.plate_overlap_report(0,0).limited);
    // A third real instance exactly overlaps the first; pairwise areas
    // 100+40+40 must yield just one 100 mm² overlapping region per layer.
    ic->set_offset(Vec3d(25,25,0));
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{ia->id(),ib->id(),ic->id()}));
    process();const auto triple=print.plate_overlap_report();
    CHECK_FALSE(triple.limited);CHECK_FALSE(triple.invalid);
    REQUIRE(triple.affected_layers>0);CHECK(triple.peak_area_mm2==Catch::Approx(100.).margin(.02));
    for(const auto& f:triple.findings)CHECK(f.pairs==3);
    const auto exact_triple=print.plate_exact_collision_report();
    CHECK_FALSE(exact_triple.limited);CHECK(exact_triple.cross_instance_pairs==3);
    CHECK(exact_triple.exact_attempts==3);CHECK(exact_triple.positive_pairs==3);
    REQUIRE(exact_triple.findings.size()==3);
    std::vector<double> volumes;for(const auto& row:exact_triple.findings){CHECK(row.verified);volumes.push_back(row.overlap_volume_mm3);}
    std::sort(volumes.begin(),volumes.end());
    CHECK(volumes[0]==Catch::Approx(160.).margin(.02));CHECK(volumes[1]==Catch::Approx(160.).margin(.02));CHECK(volumes[2]==Catch::Approx(400.).margin(.02));
    const auto limited_batch=print.plate_exact_collision_report(false,1,1000000);
    CHECK(limited_batch.limited);CHECK(limited_batch.cross_instance_pairs==3);CHECK(limited_batch.exact_attempts==1);
    CHECK(limited_batch.unchecked_pairs==2);CHECK(limited_batch.positive_pairs==1);
    const auto no_work=print.plate_exact_collision_report(false,32,0);
    CHECK(no_work.limited);CHECK(no_work.exact_attempts==0);CHECK(no_work.unchecked_pairs==3);CHECK(no_work.zero_pairs==0);
    ic->set_offset(Vec3d(175,25,0));
    REQUIRE(print.set_plate_context(Point(0,0),std::vector<ObjectID>{ia->id(),ib->id()}));
    ib->set_offset(Vec3d(65,25,0));process();
    const auto clear=print.plate_collision_report();
    CHECK_FALSE(clear.limited);CHECK(clear.instances==2);CHECK(clear.broadphase_rejected==1);
    CHECK(clear.checked_pairs==0);CHECK(clear.surface_pairs==0);CHECK(clear.suspect_component_pairs==0);
    CHECK(ic->get_offset().isApprox(Vec3d(175,25,0)));
    const auto clear_overlap=print.plate_overlap_report();
    CHECK_FALSE(clear_overlap.limited);CHECK_FALSE(clear_overlap.invalid);
    CHECK(clear_overlap.affected_layers==0);CHECK(clear_overlap.overlap_volume_mm3==0.);
    const auto exact_clear=print.plate_exact_overlap(0,1);
    REQUIRE(exact_clear.valid);CHECK(exact_clear.empty);CHECK(exact_clear.overlap_volume_mm3==0.);
    const auto exact_clear_batch=print.plate_exact_collision_report();
    CHECK_FALSE(exact_clear_batch.limited);CHECK(exact_clear_batch.cross_instance_pairs==1);
    CHECK(exact_clear_batch.separated_pairs==1);CHECK(exact_clear_batch.exact_attempts==0);
    CHECK(exact_clear_batch.positive_pairs==0);CHECK(exact_clear_batch.unverified_pairs==0);CHECK(exact_clear_batch.unchecked_pairs==0);
    CHECK(ic->get_offset().isApprox(Vec3d(175,25,0)));
}


TEST_CASE("SLA optional shell normalization preserves valid solids and rejects uncertain cavities", "[Model][SLA]")
{
    using namespace MeshBoolean;
    auto a=make_cube(10,10,4);auto b=make_cube(10,10,4);b.translate(5.f,0.f,0.f);
    auto original=a;original.merge(b);original.translate(30.f,20.f,7.f);
    const auto old=original.its.vertices;
    const auto result=sla_union_closed_shells_for_analysis(original);
    REQUIRE(result.valid);CHECK(result.changed);CHECK(result.shells==2);CHECK(result.volume==Catch::Approx(600.).margin(.03));
    CHECK(original.its.vertices==old);CHECK(original.its.indices.size()==24);
    TriangleMesh united(result.mesh);
    CHECK(united.bounding_box().min.isApprox(original.bounding_box().min,1e-6));
    CHECK(united.bounding_box().max.isApprox(original.bounding_box().max,1e-6));
    auto probe=make_cube(4,4,2);probe.translate(36.f,22.f,8.f);
    const auto hit=sla_validated_boolean(united,probe,SLABooleanOperation::Intersection);
    REQUIRE(hit.valid);CHECK(hit.result_volume==Catch::Approx(32.).margin(.02));
    const auto preserved=sla_union_closed_shells_for_analysis(a);
    REQUIRE(preserved.valid);CHECK_FALSE(preserved.changed);CHECK(preserved.volume==Catch::Approx(400.));
    auto inward=b;for(auto& f:inward.its.indices)std::swap(f[1],f[2]);
    auto uncertain=a;uncertain.merge(inward);
    CHECK_FALSE(sla_union_closed_shells_for_analysis(uncertain).valid);
    auto open=a;open.its.indices.pop_back();CHECK_FALSE(sla_union_closed_shells_for_analysis(open).valid);
}

TEST_CASE("SLA compact topology supports dense connected mesh beyond the old face cap", "[Model][SLA]")
{
    constexpr int n=400;
    indexed_triangle_set grid;
    grid.vertices.reserve(size_t(n+1)*(n+1));grid.indices.reserve(size_t(n)*n*2);
    for(int y=0;y<=n;++y)for(int x=0;x<=n;++x)
        grid.vertices.emplace_back(float(24.*x/n),float(24.*y/n),0.f);
    for(int y=0;y<n;++y)for(int x=0;x<n;++x) {
        const int a=y*(n+1)+x,b=a+1,c=a+n+1,d=c+1;
        grid.indices.emplace_back(a,b,d);grid.indices.emplace_back(a,d,c);
    }
    const TriangleMesh mesh(std::move(grid));
    REQUIRE(mesh.its.indices.size()==320000);
    const Transform3d pose=Transform3d::Identity();
    const Vec3d seed(12.,12.,0.);
    const auto begin=std::chrono::steady_clock::now();
    const auto plane=sla::support_brush_topology_samples(mesh,pose,seed,2.);
    const auto mid=std::chrono::steady_clock::now();
    const auto curved=sla::support_brush_topology_samples(mesh,pose,seed,2.,2048,200000,true);
    const auto end=std::chrono::steady_clock::now();
    REQUIRE(plane.evaluated);CHECK_FALSE(plane.limited);
    REQUIRE(curved.evaluated);CHECK_FALSE(curved.limited);
    CHECK(plane.connected_faces==mesh.its.indices.size());CHECK(curved.connected_faces==mesh.its.indices.size());
    REQUIRE(plane.positions.size()>=140);REQUIRE(curved.positions.size()==plane.positions.size());
    const sla::IndexedMesh surface(mesh);
    for(size_t i=0;i<plane.positions.size();++i) {
        CHECK(plane.positions[i].isApprox(curved.positions[i],1e-8));
        CHECK(surface.squared_distance(plane.positions[i])<1e-8);
        CHECK(plane.positions[i].x()>=-1e-5);CHECK(plane.positions[i].x()<=24.+1e-5);
        CHECK(plane.positions[i].y()>=-1e-5);CHECK(plane.positions[i].y()<=24.+1e-5);
    }
    std::cout<<"SLA dense native topology: faces="<<mesh.its.indices.size()
        <<", contacts="<<plane.positions.size()
        <<", plane_ms="<<std::chrono::duration_cast<std::chrono::milliseconds>(mid-begin).count()
        <<", curved_ms="<<std::chrono::duration_cast<std::chrono::milliseconds>(end-mid).count()<<std::endl;
}


TEST_CASE("SLA smooth wrap support samples follow a full curved manifold without tangent projection", "[Model][SLA]")
{
    // Closed cylindrical fixture: local adjacent side normals are 11.25
    // degrees apart, but opposite sides are 180 degrees from the seed.
    // The top and bottom are sharp creases and must not be traversed.
    constexpr int segments=32;
    indexed_triangle_set cylinder;
    for(int i=0;i<segments;++i){
        const double angle=2.*PI*double(i)/segments;
        const float x=float(8.*std::cos(angle)),y=float(8.*std::sin(angle));
        cylinder.vertices.emplace_back(x,y,0.f);cylinder.vertices.emplace_back(x,y,6.f);
    }
    cylinder.vertices.emplace_back(0.f,0.f,0.f);cylinder.vertices.emplace_back(0.f,0.f,6.f);
    for(int i=0;i<segments;++i){
        const int j=(i+1)%segments,a=2*i,b=2*j;
        cylinder.indices.emplace_back(a,b,b+1);cylinder.indices.emplace_back(a,b+1,a+1);
        cylinder.indices.emplace_back(2*segments,b,a);cylinder.indices.emplace_back(2*segments+1,a+1,b+1);
    }
    const TriangleMesh mesh(cylinder);
    const sla::IndexedMesh surface(mesh);
    const Vec3d seed=(mesh.its.vertices[0].cast<double>()+mesh.its.vertices[2].cast<double>()+mesh.its.vertices[3].cast<double>())/3.;
    for(int variant=0;variant<2;++variant){
        Transform3d pose=Transform3d::Identity();
        if(variant){pose.linear()=Vec3d(-1.3,.8,1.1).asDiagonal();pose.translation()=Vec3d(20,30,5);}
        const auto limited_patch=sla::support_brush_topology_samples(mesh,pose,seed,1.5,2048,200000,true);
        REQUIRE(limited_patch.evaluated);CHECK_FALSE(limited_patch.limited);
        CHECK(limited_patch.connected_faces<size_t(2*segments));
        const auto wrap=sla::support_brush_topology_samples(mesh,pose,seed,1.5,2048,200000,true,true);
        REQUIRE(wrap.evaluated);CHECK_FALSE(wrap.limited);CHECK(wrap.connected_faces==size_t(2*segments));
        REQUIRE(wrap.positions.size()>50);
        bool xp=false,xn=false,yp=false,yn=false;
        for(size_t i=0;i<wrap.positions.size();++i){
            const auto& q=wrap.positions[i];
            CHECK(surface.squared_distance(q)<1.e-7);
            CHECK(q.head<2>().norm()>7.8); // no points in the interior of sharp caps
            xp|=q.x()>6.;xn|=q.x()<-6.;yp|=q.y()>6.;yn|=q.y()<-6.;
            for(size_t j=0;j<i;++j)CHECK((pose*q-pose*wrap.positions[j]).norm()>=1.49999);
        }
        CHECK(xp);CHECK(xn);CHECK(yp);CHECK(yn);
        sla::SupportPoints points{sla::SupportPoint(seed.cast<float>(),.25f,true)};
        const auto original=points.front();
        const auto batch=sla::support_brush_add_batch(points,wrap.positions,pose,1.5,.35);
        CHECK_FALSE(batch.invalid);CHECK_FALSE(batch.limited);CHECK(batch.added>40);CHECK(points.front()==original);
        const auto cap=sla::support_brush_topology_samples(mesh,pose,seed,1.5,2,200000,true,true);
        CHECK(cap.limited);CHECK(cap.positions.empty());
        const auto work=sla::support_brush_topology_samples(mesh,pose,seed,1.5,2048,1,true,true);
        CHECK(work.limited);CHECK(work.positions.empty());
    }
    const auto invalid=sla::support_brush_topology_samples(mesh,Transform3d::Identity(),seed,1.5,2048,200000,false,true);
    CHECK_FALSE(invalid.evaluated);
}

TEST_CASE("SLA spatial batch support contact placement is identical and atomic", "[Model][SLA]")
{
    Transform3d pose=Transform3d::Identity();
    pose.linear()=Vec3d(-1.5,.75,1.).asDiagonal();
    pose.translation()=Vec3d(40.,20.,5.);
    sla::SupportPoints original;
    for(int y=0;y<9;++y)for(int x=0;x<9;++x)
        original.emplace_back(Vec3f(float(x*2),float(y*4),0.f),float(.25+.05*((x+y)%5)),(x+y)%2==0);
    std::vector<Vec3d> candidates;
    for(int y=0;y<12;++y)for(int x=0;x<12;++x)
        candidates.emplace_back(double(x*2)+.3,double(y*4)+.2,0.);
    auto reference=original;
    size_t expected=0;
    for(const auto& p:candidates)expected+=sla::support_brush_add(reference,p,pose,2.,.4);
    auto actual=original;
    const auto result=sla::support_brush_add_batch(actual,candidates,pose,2.,.4);
    CHECK_FALSE(result.limited);CHECK_FALSE(result.invalid);
    CHECK(result.added==expected);CHECK(actual==reference);
    CHECK(result.comparisons<candidates.size()*original.size());
    auto atomic=original;
    const std::vector<Vec3d> limited_points{Vec3d(100.,100.,0.),original.front().pos.cast<double>()};
    const auto limited=sla::support_brush_add_batch(atomic,limited_points,pose,2.,.4,0);
    CHECK(limited.limited);CHECK(limited.added==0);CHECK(atomic==original);
    auto invalid_points=limited_points;invalid_points[1].x()=std::numeric_limits<double>::quiet_NaN();
    const auto invalid=sla::support_brush_add_batch(atomic,invalid_points,pose,2.,.4);
    CHECK(invalid.invalid);CHECK(invalid.added==0);CHECK(atomic==original);
}

TEST_CASE("SLA spatial support batch handles ten thousand existing contacts", "[Model][SLA]")
{
    sla::SupportPoints points;
    for(int y=0;y<100;++y)for(int x=0;x<100;++x)points.emplace_back(Vec3f(float(x*3),float(y*3),0.f),.3f,false);
    const auto original=points;
    std::vector<Vec3d> candidates;
    for(size_t i=0;i<1024;++i)candidates.push_back(points[i].pos.cast<double>());
    for(int y=0;y<32;++y)for(int x=0;x<32;++x)candidates.emplace_back(3.*x,320.+3.*y,0.);
    const auto begin=std::chrono::steady_clock::now();
    const auto result=sla::support_brush_add_batch(points,candidates,Transform3d::Identity(),2.,.4);
    const auto duration=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-begin).count();
    CHECK_FALSE(result.invalid);CHECK_FALSE(result.limited);CHECK(result.added==1024);
    REQUIRE(points.size()==11024);CHECK(std::equal(original.begin(),original.end(),points.begin()));
    for(size_t i=0;i<1024;++i)CHECK(points[10000+i].pos.isApprox(candidates[1024+i].cast<float>(),1e-6f));
    CHECK(result.comparisons<100000);
    std::cout<<"SLA spatial support batch: existing=10000, candidates=2048, added="<<result.added
        <<", comparisons="<<result.comparisons<<", elapsed_ms="<<duration<<std::endl;
}


TEST_CASE("Legacy ARC SLA job inspection preserves actual layer framing and typed XY comparisons", "[Model][SLA]")
{
    const auto path=boost::filesystem::temp_directory_path()/boost::filesystem::unique_path("arc-inspect-%%%%-%%%%.gcode");
    auto write=[&](const std::string& data){
        std::ofstream f(std::filesystem::u8path(path.string()),std::ios::binary);
        f.write(data.data(),std::streamsize(data.size()));f.close();
    };
    const std::string job="G5 L2\r\nG21\r\nG90\r\n;LAYER:1\r\nG29 F1\r\n"
        ";TYPE:WALL-INNER\r\nG0 X1 Y2\r\nG1 X3 Y4\r\n"
        ";TYPE:FILL\r\nG0 X5 Y6\r\nG1 X7 Y8\r\n"
        ";TYPE:WALL-INNER\r\nG0 X1.0 Y2.0\r\nG1 X3 Y4\r\n"
        ";TYPE:FILL\r\nG0 X5 Y6\r\nG1 X7 Y9\r\nG6 Y\r\n"
        ";LAYER:2\r\n;TYPE:WALL-OUTER\r\nG0 X0 Y1\r\nG1 X10 Y11\r\nG1 X12\r\nG100\r\n";
    write(job);
    const auto inspected=inspect_arc_sla_job(path.string());
    CHECK_FALSE(inspected.canceled);CHECK(inspected.declared_layers==2);REQUIRE(inspected.layers.size()==2);
    CHECK(inspected.observed_terminal_at_end);CHECK(inspected.observed_terminal_tags==1);CHECK(inspected.observed_terminal_line_terminated);
    CHECK(inspected.layer_xy_records==10);CHECK(inspected.partial_xy_records==1);
    CHECK(inspected.min_x==Catch::Approx(0.));CHECK(inspected.max_x==Catch::Approx(10.));
    CHECK(inspected.min_y==Catch::Approx(1.));CHECK(inspected.max_y==Catch::Approx(11.));
    REQUIRE(inspected.first_groups.size()==4);
    CHECK(inspected.first_groups[2].previous_group==1);CHECK(inspected.first_groups[2].same_ordered_xy);
    CHECK(inspected.first_groups[3].previous_group==2);CHECK_FALSE(inspected.first_groups[3].same_ordered_xy);
    for(const auto& g:inspected.first_groups)CHECK(g.xy_records==2);
    CHECK(inspected.command_counts.at("G6")==1);CHECK(inspected.type_counts.at("FILL")==2);
    CHECK(inspected.total_connected_segments==8);CHECK(inspected.longest_trace_layer==1);
    const double first_length=5.*std::sqrt(8.)+std::sqrt(72.)+std::sqrt(13.);
    CHECK(inspected.layers[0].raw_trace_length==Catch::Approx(first_length));
    CHECK(inspected.layers[1].raw_trace_length==Catch::Approx(std::sqrt(200.)));
    CHECK(inspected.total_raw_trace_length==Catch::Approx(first_length+std::sqrt(200.)));
    CHECK(inspected.layers[0].connected_segments==7);CHECK(inspected.layers[0].trace_runs==1);
    CHECK(inspected.layers[0].g0_records==4);CHECK(inspected.layers[0].g1_records==4);
    CHECK(inspected.layers[1].connected_segments==1);CHECK(inspected.layers[1].trace_runs==1);
    CHECK(inspected.layers[1].max_raw_step==Catch::Approx(std::sqrt(200.)));
    CHECK(inspected.layers[0].min_x==Catch::Approx(1.));CHECK(inspected.layers[0].max_y==Catch::Approx(9.));
    ScopedTemporaryFile csv(".csv"),canceled_csv(".csv"),changed_csv(".csv");
    const auto expected_csv=arc_sla_layer_statistics_csv(inspected);
    CHECK(expected_csv.find("layer,explicit_xy,g0_xy,g1_xy,partial_xy,type_groups,trace_runs,connected_segments,raw_trace_length")==0);
    CHECK(expected_csv.find("\n1,8,4,4,0,4,1,7,")!=std::string::npos);
    CHECK(expected_csv.find("\n2,2,1,1,1,1,1,1,")!=std::string::npos);
    REQUIRE(save_arc_sla_layer_statistics_csv(path.string(),inspected,csv.string()));
    std::ifstream csv_input(std::filesystem::u8path(csv.string()),std::ios::binary);
    CHECK(std::string((std::istreambuf_iterator<char>(csv_input)),std::istreambuf_iterator<char>())==expected_csv);csv_input.close();
    CHECK_THROWS(save_arc_sla_layer_statistics_csv(path.string(),inspected,csv.string()));
    CHECK_FALSE(save_arc_sla_layer_statistics_csv(path.string(),inspected,canceled_csv.string(),[](uint64_t,uint64_t){return false;}));
    CHECK_FALSE(boost::filesystem::exists(canceled_csv.path()));
    const auto first=read_arc_sla_layer(path.string(),inspected,0);
    REQUIRE(first.groups.size()==4);REQUIRE(first.records.size()==8);
    CHECK(first.layer==1);CHECK(first.records[0].g1==false);CHECK_FALSE(first.records[0].connected_to_previous);
    CHECK(first.records[1].g1);CHECK(first.records[1].connected_to_previous);
    CHECK(first.records[2].group==2);CHECK(first.records[2].connected_to_previous);
    const auto second=read_arc_sla_layer(path.string(),inspected,1);
    REQUIRE(second.records.size()==2);REQUIRE(second.groups.size()==1);
    CHECK(second.layer==2);CHECK(second.partial_xy_records==1);
    CHECK_FALSE(second.records[0].connected_to_previous);CHECK(second.records[1].connected_to_previous);
    CHECK(second.records[1].x==Catch::Approx(10.));CHECK(second.records[1].y==Catch::Approx(11.));
    CHECK_THROWS(read_arc_sla_layer(path.string(),inspected,2));
    std::ifstream original(std::filesystem::u8path(path.string()),std::ios::binary);
    CHECK(std::string((std::istreambuf_iterator<char>(original)),std::istreambuf_iterator<char>())==job);original.close();
    CHECK(inspect_arc_sla_job(path.string(),[](uint64_t,uint64_t){return false;}).canceled);
    const auto canceled=inspect_arc_sla_job(path.string(),[](uint64_t,uint64_t){return false;});
    CHECK_THROWS(read_arc_sla_layer(path.string(),canceled,0));
    auto changed=job;changed.replace(changed.find("X10"),3,"X09");
    write(changed);
    std::filesystem::last_write_time(std::filesystem::u8path(path.string()),inspected.modified);
    CHECK_THROWS(read_arc_sla_layer(path.string(),inspected,1)); // exact-length and timestamp change fingerprint
    CHECK_THROWS(save_arc_sla_layer_statistics_csv(path.string(),inspected,changed_csv.string()));
    CHECK_FALSE(boost::filesystem::exists(changed_csv.path()));
    write(job);
    auto omit=job;omit.replace(omit.find(";LAYER:2"),8,";LAYER:3");
    write(omit);CHECK_THROWS(inspect_arc_sla_job(path.string()));
    auto duplicate=job;duplicate.replace(duplicate.find(";LAYER:2"),8,";LAYER:1");
    write(duplicate);CHECK_THROWS(inspect_arc_sla_job(path.string()));
    auto bad=job;bad.replace(bad.find("X10"),3,"Xnan");
    write(bad);CHECK_THROWS(inspect_arc_sla_job(path.string()));
    write("G5 L2\n;LAYER:1\nG0 X1 Y2\n");CHECK_THROWS(inspect_arc_sla_job(path.string()));
    write("G5 L1\n;LAYER:1\nG0 X1 X2 Y3\n");CHECK_THROWS(inspect_arc_sla_job(path.string()));
    write("G5 L1\n;LAYER:1\n"+std::string(5000,'X')+"\n");CHECK_THROWS(inspect_arc_sla_job(path.string()));
    boost::filesystem::remove(path);
}


TEST_CASE("ARC factory and controller configuration sources remain raw and separate", "[Model][SLA]")
{
    const auto parent=boost::filesystem::temp_directory_path()/boost::filesystem::unique_path("arc-config-%%%%-%%%%");
    boost::filesystem::create_directory(parent);
    const auto cfg=parent/"factory.cfg",board=parent/"controller.gcode";
    auto write=[](const auto& file,const std::string& data){
        std::ofstream f(std::filesystem::u8path(file.string()),std::ios::binary);
        f.write(data.data(),std::streamsize(data.size()));f.close();
    };
    const std::string factory="\xef\xbb\xbf[default]\r\nbuildareax=100\r\nbuildareay=101\r\nbuildareaz=200\r\n"
        "Pumpingenable=2\r\nresintemperature=17\r\nunknown=raw-text\r\n";
    const std::string controller="; sample \xb2\xe2\xca\xd4\r\nM606 X100 Y99 Z200 S12\r\nM699 R7\r\nM1000\r\n";
    write(cfg,factory);write(board,controller);
    const auto f=inspect_arc_factory_cfg(cfg.string());const auto b=inspect_arc_controller_config(board.string());
    REQUIRE(f.settings.size()==6);CHECK(f.duplicate_keys==0);
    CHECK(f.settings[3].key=="Pumpingenable");CHECK(f.settings[3].value=="2");
    REQUIRE(b.records.size()==3);CHECK(b.terminal_marker);CHECK(b.non_ascii_comments);
    CHECK(b.records[1].tag=="M699");CHECK(b.records[1].fields.front().value=="7");
    const auto cross=compare_arc_build_area(f,b);REQUIRE(cross.size()==3);
    CHECK(cross[0].match==ArcSourceMatch::NumericallyEqual);
    CHECK(cross[1].match==ArcSourceMatch::NumericallyDifferent);
    CHECK(cross[1].cfg_value=="101");CHECK(cross[1].controller_value=="99");
    CHECK(cross[2].match==ArcSourceMatch::NumericallyEqual);
    auto read=[](const auto& file){std::ifstream f(std::filesystem::u8path(file.string()),std::ios::binary);return std::string(std::istreambuf_iterator<char>(f),std::istreambuf_iterator<char>());};
    CHECK(read(cfg)==factory);CHECK(read(board)==controller);
    write(cfg,factory+"buildareax=900\n");
    const auto duplicate=inspect_arc_factory_cfg(cfg.string());CHECK(duplicate.duplicate_keys==1);
    CHECK(compare_arc_build_area(duplicate,b)[0].match==ArcSourceMatch::MissingOrAmbiguous);
    write(board,"M606 X100 Y99 Z200\nM606 X100 Y99 Z200\nM1000\n");
    const auto tags=inspect_arc_controller_config(board.string());CHECK(tags.duplicate_tags==1);
    CHECK(compare_arc_build_area(f,tags)[1].match==ArcSourceMatch::MissingOrAmbiguous);
    write(board,"M606 X100 X90 Y99 Zbad\nM1000\n");
    const auto fields=inspect_arc_controller_config(board.string());CHECK(fields.duplicate_fields==1);
    CHECK(compare_arc_build_area(f,fields)[0].match==ArcSourceMatch::MissingOrAmbiguous);
    CHECK(compare_arc_build_area(f,fields)[2].match==ArcSourceMatch::NonNumeric);
    write(board,"M606 X100\n");CHECK_THROWS(inspect_arc_controller_config(board.string()));
    write(board,"M1000\nM606 X100\n");CHECK_THROWS(inspect_arc_controller_config(board.string()));
    write(cfg,"field=1\n");CHECK_THROWS(inspect_arc_factory_cfg(cfg.string()));
    boost::filesystem::remove_all(parent);
}


TEST_CASE("SLA orientation comparison uses real physical instance geometry and bounded work", "[Model][SLA]")
{
    const auto box=make_cube(10,20,30);
    const auto advice=sla::analyze_orientation_options(box,Transform3d::Identity());
    REQUIRE(advice.evaluated);CHECK_FALSE(advice.coarse);CHECK(advice.triangles==12);CHECK(advice.candidates>100);
    CHECK(advice.options[0].height_mm==Catch::Approx(30.));
    CHECK(advice.options[0].downward_area_mm2==Catch::Approx(200.));
    CHECK(advice.options[0].xy_box_area_mm2==Catch::Approx(200.));
    CHECK(advice.options[1].height_mm==Catch::Approx(10.).margin(1.e-5));
    CHECK(advice.options[2].downward_area_mm2<=advice.options[0].downward_area_mm2);
    CHECK(advice.options[4].radians==Catch::Approx(PI/6.));
    const auto& tilt=advice.options[4];const Matrix3d r=Eigen::AngleAxisd(tilt.radians,tilt.axis).toRotationMatrix();
    CHECK(tilt.height_mm==Catch::Approx(30.*std::abs(r(2,2))+20.*std::abs(r(2,1))));
    Transform3d mirrored=Transform3d::Identity();mirrored.linear()=Vec3d(-2,1,1).asDiagonal();mirrored.translation()=Vec3d(900,450,300);
    const auto physical=sla::analyze_orientation_options(box,mirrored);
    REQUIRE(physical.evaluated);CHECK(physical.options[0].height_mm==Catch::Approx(30.));
    CHECK(physical.options[0].downward_area_mm2==Catch::Approx(400.));
    CHECK(physical.options[0].xy_box_area_mm2==Catch::Approx(400.));
    CHECK(physical.options[1].height_mm==Catch::Approx(20.).margin(1.e-5));
    const size_t work=box.its.vertices.size()+box.its.indices.size();
    const auto coarse=sla::analyze_orientation_options(box,Transform3d::Identity(),8*work);
    REQUIRE(coarse.evaluated);CHECK(coarse.coarse);CHECK(coarse.candidates<=8);
    const auto denied=sla::analyze_orientation_options(box,Transform3d::Identity(),7*work);
    CHECK(denied.limited);CHECK_FALSE(denied.evaluated);
}

TEST_CASE("SLA orientation applies only selected physical instance without moving siblings", "[Model][SLA]")
{
    Model model;auto* object=model.add_object("orientation fixtures","",make_cube(10,20,30));
    auto* sibling=object->add_instance();
    sibling->set_offset(Vec3d(4,10,3));sibling->set_rotation(Vec3d(.1,.2,.3));
    auto* picked=object->add_instance();picked->set_offset(Vec3d(80,20,7));
    picked->set_scaling_factor(Vec3d(2,1,1));picked->set_mirror(Vec3d(-1,1,1));
    const Transform3d sibling_before=sibling->get_matrix(),picked_before=picked->get_matrix();
    const auto report=sla::analyze_orientation_options(object->raw_mesh(),picked_before);
    REQUIRE(report.evaluated);
    const auto option=report.options[4];
    REQUIRE(sla::apply_orientation_option_to_instance(*object,1,option,picked_before));
    CHECK(sibling->get_matrix().matrix().isApprox(sibling_before.matrix(),1.e-10));
    CHECK((picked->get_scaling_factor()-Vec3d(2,1,1)).norm()<1.e-10);
    CHECK((picked->get_mirror()-Vec3d(-1,1,1)).norm()<1.e-10);
    CHECK(picked->get_offset().x()==Catch::Approx(80.));CHECK(picked->get_offset().y()==Catch::Approx(20.));
    CHECK(object->instance_bounding_box(1).min.z()==Catch::Approx(0.).margin(1.e-5));
    CHECK(object->instance_bounding_box(1).size().z()==Catch::Approx(option.height_mm).margin(1.e-5));
    const Transform3d moved=picked->get_matrix();
    CHECK_FALSE(sla::apply_orientation_option_to_instance(*object,1,option,picked_before));
    CHECK(picked->get_matrix().matrix().isApprox(moved.matrix(),1.e-10));
    auto invalid=option;invalid.height_mm+=1.;
    CHECK_FALSE(sla::apply_orientation_option_to_instance(*object,1,invalid,moved));
    CHECK(picked->get_matrix().matrix().isApprox(moved.matrix(),1.e-10));
    CHECK(sibling->get_matrix().matrix().isApprox(sibling_before.matrix(),1.e-10));
}



TEST_CASE("SLA orientation section advice uses actual model-only contours at physical sampled heights", "[Model][SLA]")
{
    const auto box=make_cube(10,20,30);
    const auto advice=sla::analyze_orientation_options(box,Transform3d::Identity());
    REQUIRE(advice.evaluated);
    const auto sections=sla::analyze_orientation_sections(box,Transform3d::Identity(),advice);
    REQUIRE(sections.evaluated);CHECK(sections.samples_per_option==24);
    CHECK(sections.options[0].peak_mm2==Catch::Approx(200.).margin(.01));
    CHECK(sections.options[0].mean_mm2==Catch::Approx(200.).margin(.01));
    CHECK(sections.options[1].peak_mm2==Catch::Approx(600.).margin(.03));
    CHECK(sections.options[1].mean_mm2==Catch::Approx(600.).margin(.03));
    CHECK(sections.options[0].peak_z_mm>0.);CHECK(sections.options[0].peak_z_mm<30.);
    CHECK(sections.options[sections.best_option].peak_mm2<=sections.options[0].peak_mm2);
    Transform3d mirrored=Transform3d::Identity();mirrored.linear()=Vec3d(-2,1,1).asDiagonal();mirrored.translation()=Vec3d(10,20,50);
    const auto physical=sla::analyze_orientation_options(box,mirrored);
    REQUIRE(physical.evaluated);
    const auto mirror_sections=sla::analyze_orientation_sections(box,mirrored,physical);
    REQUIRE(mirror_sections.evaluated);CHECK(mirror_sections.options[0].peak_mm2==Catch::Approx(400.).margin(.02));
    auto open=box;open.its.indices.pop_back();
    const auto denied=sla::analyze_orientation_sections(open,Transform3d::Identity(),advice);
    CHECK_FALSE(denied.evaluated);CHECK(denied.open_mesh);
    const auto limited=sla::analyze_orientation_sections(box,Transform3d::Identity(),advice,5*box.its.indices.size()*7);
    CHECK_FALSE(limited.evaluated);CHECK(limited.limited);
    const auto coarse=sla::analyze_orientation_sections(box,Transform3d::Identity(),advice,5*box.its.indices.size()*8);
    REQUIRE(coarse.evaluated);CHECK(coarse.samples_per_option==8);CHECK(coarse.options[0].peak_mm2==Catch::Approx(200.).margin(.01));
}

TEST_CASE("SLA orientation full model-only layer profile uses nominal physical pitch and partial final layer", "[Model][SLA]")
{
    const auto box=make_cube(10,20,1.25);
    const auto advice=sla::analyze_orientation_options(box,Transform3d::Identity());REQUIRE(advice.evaluated);
    const auto result=sla::analyze_orientation_layer_profile(box,Transform3d::Identity(),advice.options[0],.2);
    REQUIRE(result.evaluated);REQUIRE(result.layers.size()==7);
    CHECK(result.peak_mm2==Catch::Approx(200.).margin(.01));CHECK(result.largest_change_mm2==Catch::Approx(0.).margin(.01));
    CHECK(result.volume_mm3==Catch::Approx(250.).margin(.02));CHECK(result.layers.back().thickness_mm==Catch::Approx(.05));
    CHECK(result.layers.back().z_mm==Catch::Approx(1.225));
    for(const auto& layer:result.layers)CHECK(layer.area_mm2==Catch::Approx(200.).margin(.01));
    Transform3d mirrored=Transform3d::Identity();mirrored.linear()=Vec3d(-2,1,1).asDiagonal();
    const auto other=sla::analyze_orientation_layer_profile(box,mirrored,advice.options[0],.2);
    REQUIRE(other.evaluated);CHECK(other.peak_mm2==Catch::Approx(400.).margin(.01));CHECK(other.volume_mm3==Catch::Approx(500.).margin(.02));
    const auto limited=sla::analyze_orientation_layer_profile(box,Transform3d::Identity(),advice.options[0],.2,box.its.indices.size()*6);
    CHECK_FALSE(limited.evaluated);CHECK(limited.limited);CHECK(limited.layers.empty());
    auto open=box;open.its.indices.pop_back();const auto invalid=sla::analyze_orientation_layer_profile(open,Transform3d::Identity(),advice.options[0],.2);
    CHECK_FALSE(invalid.evaluated);CHECK(invalid.open_mesh);CHECK(invalid.layers.empty());
    CHECK_FALSE(sla::analyze_orientation_layer_profile(box,Transform3d::Identity(),advice.options[0],0.).evaluated);
}

TEST_CASE("SLA nominal orientation layer profile detects true disconnected model-only regions and area gaps", "[Model][SLA]")
{
    auto first=make_cube(10,10,1);auto floating=make_cube(4,5,1);floating.translate(0.f,0.f,2.f);first.merge(floating);
    const auto advice=sla::analyze_orientation_options(first,Transform3d::Identity());REQUIRE(advice.evaluated);
    const auto profile=sla::analyze_orientation_layer_profile(first,Transform3d::Identity(),advice.options[0],.5);
    REQUIRE(profile.evaluated);REQUIRE(profile.connectivity_evaluated);REQUIRE(profile.layers.size()==6);
    CHECK(profile.island_layers==1);CHECK(profile.island_regions==1);CHECK(profile.peak_island_layer==4);
    CHECK(profile.peak_island_mm2==Catch::Approx(20.).margin(.01));CHECK(profile.peak_uncovered_mm2==Catch::Approx(20.).margin(.01));
    CHECK(profile.layers[0].islands==0);CHECK(profile.layers[4].islands==1);CHECK(profile.layers[5].islands==0);
    auto stepped=make_cube(10,10,1);auto above=make_cube(10,10,1);above.translate(5.f,0.f,1.f);stepped.merge(above);
    const auto contact=sla::analyze_orientation_layer_profile(stepped,Transform3d::Identity(),advice.options[0],.5);
    REQUIRE(contact.evaluated);REQUIRE(contact.connectivity_evaluated);CHECK(contact.island_regions==0);
    CHECK(contact.peak_uncovered_mm2==Catch::Approx(50.).margin(.02));
    const auto limited=sla::analyze_orientation_layer_profile(first,Transform3d::Identity(),advice.options[0],.5,12000000,1);
    REQUIRE(limited.evaluated);CHECK_FALSE(limited.connectivity_evaluated);CHECK(limited.connectivity_limited);CHECK(limited.island_regions==0);
    for(const auto& layer:limited.layers){CHECK(layer.island_mm2==0.);CHECK(layer.uncovered_mm2==0.);}
}

TEST_CASE("SLA automatic nominal orientation comparison ranks only complete physical layer risks", "[Model][SLA]")
{
    const auto box=make_cube(10,20,30);const auto advice=sla::analyze_orientation_options(box,Transform3d::Identity());REQUIRE(advice.evaluated);
    const auto result=sla::compare_orientation_layer_risks(box,Transform3d::Identity(),advice,.5);
    REQUIRE(result.evaluated);CHECK(result.options[0].layer_count==60);CHECK(result.options[0].peak_mm2==Catch::Approx(200.).margin(.02));
    CHECK(result.options[0].island_regions==0);CHECK(result.options[0].peak_uncovered_mm2==Catch::Approx(0.).margin(.02));
    CHECK(result.options[1].layer_count==20);CHECK(result.options[1].peak_mm2==Catch::Approx(600.).margin(.03));
    for(size_t i=0;i<advice.options.size();++i){
        const auto independent=sla::analyze_orientation_layer_profile(box,Transform3d::Identity(),advice.options[i],.5);
        REQUIRE(independent.evaluated);REQUIRE(independent.connectivity_evaluated);
        CHECK(result.options[i].peak_mm2==Catch::Approx(independent.peak_mm2));CHECK(result.options[i].island_regions==independent.island_regions);
    }
    CHECK(result.options[result.best_option].peak_island_mm2==Catch::Approx(0.).margin(.01));
    CHECK(result.options[result.best_option].peak_uncovered_mm2==Catch::Approx(0.).margin(.01));
    CHECK(result.options[result.best_option].peak_mm2<=result.options[0].peak_mm2+.01);
    const auto limited=sla::compare_orientation_layer_risks(box,Transform3d::Identity(),advice,.5,5,2000000);
    CHECK_FALSE(limited.evaluated);CHECK(limited.limited);CHECK(limited.options[0].layer_count==0);
    const auto contour_limited=sla::compare_orientation_layer_risks(box,Transform3d::Identity(),advice,.5,12000000,5);
    CHECK_FALSE(contour_limited.evaluated);CHECK(contour_limited.limited);
}

TEST_CASE("Legacy ARC read-only reference ending is distinct from layer framing and raw SUPPORT groups", "[Model][SLA]")
{
    ScopedTemporaryFile source(".gcode");
    auto write=[&](const std::string& data){std::ofstream out(std::filesystem::u8path(source.string()),std::ios::binary);out.write(data.data(),std::streamsize(data.size()));};
    const std::string support="G5 L2\n;LAYER:1\n;TYPE:SUPPORT\nG0 X185 Y2\nG1 X186 Y3\n"
        ";LAYER:2\n;TYPE:SUPPORT\nG0 X5 Y6\nG1 X7 Y8\n;TYPE:WALL-OUTER\nG0 X8 Y9\nG1 X9 Y10\n;TYPE:SUPPORT-INTERFACE\nG0 X10 Y11\nG1 X11 Y12\n";
    write(support);
    const auto truncated=inspect_arc_sla_job(source.string());REQUIRE(truncated.layers.size()==2);CHECK(truncated.declared_layers==2);
    CHECK_FALSE(truncated.observed_terminal_at_end);CHECK(truncated.observed_terminal_tags==0);CHECK(truncated.layer_xy_records==8);
    CHECK(truncated.max_x==Catch::Approx(186.)); // raw units only, not 186 physical mm
    const auto first=read_arc_sla_layer(source.string(),truncated,0);REQUIRE(first.groups==std::vector<std::string>{"SUPPORT"});REQUIRE(first.records.size()==2);
    CHECK(first.records[0].group==1);CHECK(first.records[0].x==Catch::Approx(185.));CHECK(first.records[1].g1);
    const auto second=read_arc_sla_layer(source.string(),truncated,1);REQUIRE(second.groups.size()==3);REQUIRE(second.records.size()==6);
    CHECK(second.groups[0]=="SUPPORT");CHECK(second.groups[1]=="WALL-OUTER");CHECK(second.groups[2]=="SUPPORT-INTERFACE");
    CHECK(second.records[0].group==1);CHECK(second.records[2].group==2);CHECK(second.records[4].group==3);
    const auto all=summarize_arc_sla_layer_group(second,0);CHECK(all.visible.xy_records==6);CHECK(all.visible.connected_segments==5);CHECK(all.excluded_incoming_segments==0);
    const auto supported=summarize_arc_sla_layer_group(second,1);CHECK(supported.visible.xy_records==2);CHECK(supported.visible.connected_segments==1);CHECK(supported.excluded_incoming_segments==0);
    const auto interface_group=summarize_arc_sla_layer_group(second,3);CHECK(interface_group.visible.xy_records==2);CHECK(interface_group.visible.connected_segments==1);CHECK(interface_group.excluded_incoming_segments==1);
    CHECK(interface_group.visible.raw_trace_length==Catch::Approx(std::sqrt(2.)));CHECK(interface_group.visible.g0_records==1);CHECK(interface_group.visible.g1_records==1);
    CHECK(interface_group.visible.min_x==Catch::Approx(10.));CHECK(interface_group.visible.max_x==Catch::Approx(11.));
    CHECK_THROWS(summarize_arc_sla_layer_group(second,4));
    CHECK(truncated.type_counts.at("SUPPORT")==2);CHECK(truncated.type_counts.at("SUPPORT-INTERFACE")==1);
    const auto& support_trace=truncated.label_traces.at("SUPPORT");CHECK(support_trace.groups==2);CHECK(support_trace.layers_with_xy==2);
    CHECK(support_trace.trace.xy_records==4);CHECK(support_trace.trace.connected_segments==2);CHECK(support_trace.incoming_boundary_segments==0);
    CHECK(support_trace.trace.raw_trace_length==Catch::Approx(std::sqrt(2.)+std::sqrt(8.)));
    const auto& interface_trace=truncated.label_traces.at("SUPPORT-INTERFACE");CHECK(interface_trace.groups==1);CHECK(interface_trace.layers_with_xy==1);
    CHECK(interface_trace.trace.xy_records==2);CHECK(interface_trace.trace.connected_segments==1);CHECK(interface_trace.incoming_boundary_segments==1);
    CHECK(interface_trace.trace.raw_trace_length==Catch::Approx(std::sqrt(2.)));CHECK(truncated.unlabeled_trace.trace.xy_records==0);

    write(support+"G100\n");const auto observed=inspect_arc_sla_job(source.string());CHECK(observed.observed_terminal_at_end);CHECK(observed.observed_terminal_tags==1);CHECK(observed.observed_terminal_line_terminated);
    CHECK(observed.layers.size()==truncated.layers.size());CHECK(observed.layer_xy_records==truncated.layer_xy_records);
    write(support+"G100");const auto unfinished_line=inspect_arc_sla_job(source.string());CHECK_FALSE(unfinished_line.observed_terminal_at_end);CHECK_FALSE(unfinished_line.observed_terminal_line_terminated);
    write(support+"G100 X1\n");CHECK_FALSE(inspect_arc_sla_job(source.string()).observed_terminal_at_end);
    write(support+"G100 ;not bare\n");CHECK_FALSE(inspect_arc_sla_job(source.string()).observed_terminal_at_end);
    write(support+"G100\nG100\n");CHECK_FALSE(inspect_arc_sla_job(source.string()).observed_terminal_at_end);
    write(support+"G100\n;TYPE:SUPPORT\n");CHECK_FALSE(inspect_arc_sla_job(source.string()).observed_terminal_at_end);
    write(support+"G100\nG1 X12 Y13\n");CHECK_FALSE(inspect_arc_sla_job(source.string()).observed_terminal_at_end);
}

TEST_CASE("SLA bore core review distinguishes real model and support slice residuals", "[Model][SLA]")
{
    const auto box=make_cube(10,10,10);
    ExPolygons section{ExPolygon{Point(0,0),Point(scaled(10.),0),Point(scaled(10.),scaled(10.)),Point(0,scaled(10.))}};
    const sla::DrainHoles holes{sla::DrainHole(Vec3f(5,5,0),Vec3f(0,0,1),2.f,5.f)};
    const std::vector<SLADrainCoreLayerView> sample{{&section,&section,1.,.5,7},{&section,nullptr,2.,.5,9}};
    const auto report=analyze_sla_drain_cores(box,holes,sample);REQUIRE(report.evaluated);REQUIRE(report.holes.size()==1);
    const auto& hole=report.holes.front();CHECK(hole.sampled_layers==2);CHECK(hole.original_shell_layers==2);CHECK(hole.model_residual_layers==2);CHECK(hole.support_residual_layers==1);
    CHECK(hole.original_core_mm3==Catch::Approx(hole.model_residual_mm3).margin(.001));CHECK(hole.support_residual_mm3==Catch::Approx(hole.model_residual_mm3*.5).margin(.001));
    REQUIRE(hole.samples.size()==2);CHECK(hole.samples[0].slice_record==7);CHECK(hole.samples[1].slice_record==9);
    CHECK(hole.model_peak.slice_record==7);CHECK(hole.support_peak.slice_record==7);CHECK(hole.model_peak.z_mm==Catch::Approx(1.));
    CHECK(hole.model_peak.model_area_mm2>4.);CHECK(hole.samples[1].support_area_mm2==0.);
    const auto selected=analyze_sla_drain_cores(box,holes,sample,12000000,2000000,1,7);REQUIRE(selected.evaluated);
    REQUIRE(selected.section.sample.slice_record==7);CHECK(selected.section.hole_index==1);CHECK_FALSE(selected.section.core.empty());
    CHECK_FALSE(selected.section.original_overlap.empty());CHECK_FALSE(selected.section.model_overlap.empty());CHECK_FALSE(selected.section.support_overlap.empty());
    double area=0.;for(const auto& poly:selected.section.model_overlap)area+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
    CHECK(area==Catch::Approx(selected.section.sample.model_area_mm2));
    const auto empty=analyze_sla_drain_cores(box,holes,sample,12000000,2000000,1,8);REQUIRE(empty.evaluated);CHECK(empty.section.hole_index==0);CHECK(empty.section.core.empty());
    const std::vector<SLADrainCoreLayerView> clear{{nullptr,nullptr,1.,.5,7},{nullptr,nullptr,2.,.5,8},{nullptr,nullptr,3.,.5,9}};
    const auto continuous=analyze_sla_drain_cores(box,holes,clear,12000000,2000000,0,0,true);REQUIRE(continuous.evaluated);REQUIRE(continuous.holes.size()==1);
    CHECK(continuous.holes[0].connectivity.continuous);CHECK(continuous.holes[0].connectivity.minimum_transition_mm2>4.);
    auto blocked=clear;blocked[1].support=&section;const auto closed=analyze_sla_drain_cores(box,holes,blocked,12000000,2000000,0,0,true);
    REQUIRE(closed.evaluated);CHECK_FALSE(closed.holes[0].connectivity.continuous);CHECK(closed.holes[0].connectivity.first_unreachable_record==8);
    const auto denied=analyze_sla_drain_cores(box,holes,sample,1);CHECK_FALSE(denied.evaluated);CHECK(denied.limited);CHECK(denied.holes.empty());
}

TEST_CASE("SLA bore monotone free regions cannot jump between disconnected components", "[Model][SLA]")
{
    auto rect=[](double x){return ExPolygon{Point(scaled(x),0),Point(scaled(x+2.),0),Point(scaled(x+2.),scaled(2.)),Point(scaled(x),scaled(2.))};};
    const auto a=rect(0.),b=rect(10.);const std::vector<SLADrainOpenLayer> split{{1,{a}},{2,{a,b}},{3,{b}}};
    size_t contour=10000,pairs=100;auto disconnected=analyze_sla_bore_connectivity(split,contour,pairs);REQUIRE(disconnected.evaluated);CHECK_FALSE(disconnected.continuous);CHECK(disconnected.first_unreachable_record==3);
    const std::vector<SLADrainOpenLayer> connected{{1,{a}},{2,{a,b}},{3,{a}}};auto pass=analyze_sla_bore_connectivity(connected,contour,pairs);REQUIRE(pass.evaluated);CHECK(pass.continuous);CHECK(pass.minimum_transition_mm2==Catch::Approx(4.));
    const std::vector<SLADrainOpenLayer> gap{{1,{a}},{3,{a}}};auto unverified=analyze_sla_bore_connectivity(gap,contour,pairs);CHECK_FALSE(unverified.evaluated);CHECK(unverified.gaps==1);CHECK_FALSE(unverified.continuous);
    size_t zero=0;CHECK(analyze_sla_bore_connectivity(connected,contour,zero).limited);
}

TEST_CASE("SLA support-only reachability preserves component identity across layers", "[Model][SLA]")
{
    auto rect=[](double x){return ExPolygon{Point(scaled(x),0),Point(scaled(x+2.),0),Point(scaled(x+2.),scaled(2.)),Point(scaled(x),scaled(2.))};};
    const auto a=rect(0.),b=rect(10.);size_t vertices=10000,pairs=100;
    auto seed=sla_support_chain_step({a},{},true,vertices,pairs);REQUIRE(seed.reachable.size()==1);CHECK(seed.unlinked_regions==0);
    auto middle=sla_support_chain_step({a,b},seed.reachable,false,vertices,pairs);CHECK(middle.regions==2);CHECK(middle.unlinked_regions==1);CHECK(middle.unlinked_area_mm2==Catch::Approx(4.));
    auto high=sla_support_chain_step({b},middle.reachable,false,vertices,pairs);CHECK(high.unlinked_regions==1);CHECK(high.reachable.empty());
    auto absent=sla_support_chain_step({a},{},false,vertices,pairs);CHECK(absent.unlinked_regions==1);
    size_t no_pairs=0;CHECK(sla_support_chain_step({a},seed.reachable,false,vertices,no_pairs).limited);
}

TEST_CASE("SLA batch source-layer repair verifies two real disconnected model origins", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();TriangleMesh mesh=make_cube(8,8,4);
    TriangleMesh upper=make_cube(6,6,3);upper.translate(12.f,0.f,4.f);mesh.merge(upper);
    TriangleMesh higher=make_cube(6,6,3);higher.translate(24.f,0.f,8.f);mesh.merge(higher);
    object->add_volume(mesh,false);object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    const sla::SupportPoint existing(Vec3f(4.f,4.f,0.f),.4f,false);object->replace_sla_support_points({existing});
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;options.supports_enable.value=true;options.support_object_elevation.value=5.;options.support_head_front_diameter.value=.8;
    options.pad_enable.value=false;options.hollowing_enable.value=false;options.layer_height.value=.25;options.initial_layer_height.value=.25;options.display_width.value=100.;options.display_height.value=80.;options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.display_mirror_x.value=false;options.display_mirror_y.value=false;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);auto process=[&]{print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));print.set_task(PrintBase::TaskParams());print.process();print.finalize();REQUIRE(print.exposure_stack_ready());};process();
    const auto before=print.island_report();std::vector<size_t> selected;
    for(size_t layer:before.affected_layer_indices){const auto plan=print.island_support_plan(.01,2,1.5,{},.20,layer);if(!plan.limited&&plan.added_points)selected.push_back(layer);}REQUIRE(selected.size()>=2);
    const auto plan=print.island_support_plan(.01,2,1.5,{},.20,{},selected);REQUIRE_FALSE(plan.limited);REQUIRE(plan.edits.size()==1);CHECK(plan.edits.front().points.front()==existing);CHECK(object->sla_support_points.size()==1);
    bool first=false,second=false;const sla::IndexedMesh real(mesh);for(size_t i=1;i<plan.edits.front().points.size();++i){const auto& point=plan.edits.front().points[i];CHECK(real.squared_distance(point.pos.cast<double>())<1e-8);first|=point.pos.x()>12.f&&point.pos.x()<18.f&&std::abs(point.pos.z()-4.f)<1e-4f;second|=point.pos.x()>24.f&&point.pos.x()<30.f&&std::abs(point.pos.z()-8.f)<1e-4f;}CHECK(first);CHECK(second);
    object->replace_sla_support_points(plan.edits.front().points);process();CHECK(print.island_report().disconnected_regions<before.disconnected_regions);CHECK(object->sla_support_points.front()==existing);
}

TEST_CASE("Legacy Photon v1 preserves original binary exposure and nonmonotone Z records", "[Model][SLA]")
{
    std::vector<uint8_t> bytes(222,0);auto put32=[&](size_t o,uint32_t v){for(size_t i=0;i<4;++i)bytes[o+i]=uint8_t(v>>(8*i));};
    auto putf=[&](size_t o,float f){uint32_t v=0;std::memcpy(&v,&f,4);put32(o,v);};
    put32(0,0x12fd0019);put32(4,1);putf(8,4.f);putf(12,2.f);putf(16,20.f);putf(32,.05f);putf(36,3.f);putf(40,20.f);putf(44,1.f);
    put32(48,1);put32(52,4);put32(56,2);put32(64,108);put32(68,3);put32(80,1);
    for(size_t i=0;i<3;++i){const size_t at=108+i*36;putf(at,i==2?.025f:.05f);putf(at+4,3.f);putf(at+8,1.f);put32(at+12,uint32_t(216+i*2));put32(at+16,2);}
    const std::array<uint8_t,6> runs{0x84,4,4,4,2,0x86};std::copy(runs.begin(),runs.end(),bytes.begin()+216);
    ScopedTemporaryFile path(".photon");auto save=[&]{std::ofstream out(std::filesystem::u8path(path.string()),std::ios::binary);out.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());REQUIRE(bool(out));};save();
    const auto result=inspect_ctb_family(path.string());REQUIRE(result.version==1);CHECK(result.cbddlp);CHECK(result.plane_count==1);CHECK(result.layer_count==3);CHECK(result.repeated_z_records==1);CHECK(result.decreasing_z_records==1);CHECK(result.white==10);CHECK(result.black==14);CHECK(result.machine.empty());
    CHECK((read_ctb_family_layer(path.string(),result,0).pixels==std::vector<uint8_t>{255,255,255,255,0,0,0,0}));
    CHECK((read_ctb_family_layer(path.string(),result,2).pixels==std::vector<uint8_t>{0,0,255,255,255,255,255,255}));
    CHECK_THROWS(inspect_ctb_family_v2(path.string()));CHECK_THROWS(read_ctb_family_v2_layer(path.string(),result,0));
    ScopedTemporaryFile png(".png");std::filesystem::remove(std::filesystem::u8path(png.string()));save_ctb_family_layer_png(path.string(),result,2,0,png.string());CHECK(std::filesystem::file_size(std::filesystem::u8path(png.string()))>0);
    bytes[84]=1;save();CHECK_THROWS(inspect_ctb_family(path.string()));bytes[84]=0;bytes[221]=0x85;save();CHECK_THROWS(inspect_ctb_family(path.string()));bytes[221]=0x86;bytes[128]=1;save();CHECK_THROWS(inspect_ctb_family(path.string()));
}

TEST_CASE("Photon Workshop PWS v1 preserves original single-plane binary exposure", "[Model][SLA]")
{
    constexpr uint32_t table=174,data=258;
    std::vector<uint8_t> bytes(262,0);auto u=[&](size_t at,uint32_t v){for(size_t i=0;i<4;++i)bytes[at+i]=uint8_t(v>>(8*i));};
    auto f=[&](size_t at,float v){uint32_t b=0;std::memcpy(&b,&v,4);u(at,b);};
    auto mark=[&](size_t at,const char* name){std::copy(name,name+std::strlen(name),bytes.begin()+at);};
    mark(0,"ANYCUBIC");u(12,1);u(16,4);u(20,48);u(28,144);u(36,table);u(44,data);
    mark(48,"HEADER");u(60,80);f(64,1000.f);f(68,.05f);f(72,4.f);f(76,1.f);f(80,60.f);f(84,1.f);f(88,6.f);f(92,3.f);f(96,3.f);u(104,1);u(108,4);u(112,2);
    mark(144,"PREVIEW");u(156,14);u(160,1);u(164,'*');u(168,1);bytes[172]=255;bytes[173]=255;
    mark(table,"LAYERDEF");u(table+12,68);u(table+16,2);
    for(size_t i=0;i<2;++i){const size_t at=table+20+i*32;u(at,data+uint32_t(i*2));u(at+4,2);f(at+8,6.f);f(at+12,3.f);f(at+16,i?4.f:60.f);}
    bytes[258]=0x84;bytes[259]=4;bytes[260]=2;bytes[261]=0x86;
    ScopedTemporaryFile path(".pws");auto save=[&]{std::ofstream out(std::filesystem::u8path(path.string()),std::ios::binary);out.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());REQUIRE(bool(out));};save();
    const auto result=inspect_pws_v1(path.string());const auto& r=result.raster;
    REQUIRE(r.layer_count==2);CHECK(r.width==4);CHECK(r.height==2);CHECK(r.white==10);CHECK(r.black==6);CHECK(result.pixel_size_um==1000.f);CHECK(r.platform_x==4.f);CHECK(r.platform_y==2.f);
    CHECK(std::isnan(r.layers[0].z));CHECK(r.layers[0].exposure==60.f);CHECK(r.layers[1].exposure==4.f);
    CHECK((read_pws_v1_layer(path.string(),result,0).pixels==std::vector<uint8_t>{255,255,255,255,0,0,0,0}));
    CHECK((read_pws_v1_layer(path.string(),result,1).pixels==std::vector<uint8_t>{0,0,255,255,255,255,255,255}));
    ScopedTemporaryFile png(".png"),zip(".zip");std::filesystem::remove(std::filesystem::u8path(png.string()));std::filesystem::remove(std::filesystem::u8path(zip.string()));save_pws_v1_layer_png(path.string(),result,1,png.string());CHECK(std::filesystem::file_size(std::filesystem::u8path(png.string()))>0);
    REQUIRE(export_pws_v1_exposure_zip(path.string(),result,zip.string()));CHECK(std::filesystem::file_size(std::filesystem::u8path(zip.string()))>0);
    std::ifstream source(std::filesystem::u8path(path.string()),std::ios::binary);const std::vector<uint8_t> unchanged((std::istreambuf_iterator<char>(source)),std::istreambuf_iterator<char>());source.close();CHECK(unchanged==bytes);
    CHECK_THROWS(inspect_ctb_family(path.string()));
    // Real matched-target conversion logic uses only a synthetic, known
    // unmirrored PWS v1 template and retains its motion settings.
    const auto baseline=bytes;
    bytes[172]=0;bytes[173]=0;f(100,12.f);f(116,10.f);f(120,25.f);u(132,123);save();const auto target_fixture=bytes;
    ScopedTemporaryFile pws_source(".sl1"),pws_output(".pws"),pws_bad_source(".sl1"),pws_refused(".pws");
    const std::array<std::array<uint8_t,8>,2> masks{{{{255,0,255,0,0,255,255,0}},{{0,255,0,255,255,0,0,255}}}};
    auto write_source=[&](const std::string& filename,bool gray,bool mirror){
        Zipper archive(filename,Zipper::NO_COMPRESSION);
        archive.add_entry("config.ini");archive<<"jobDir = pws_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 4\nexpTimeFirst = 60\n";
        archive.add_entry("prusaslicer.ini");archive<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = "<<(mirror?1:0)<<"\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 4\ninitial_exposure_time = 60\n";
        for(size_t i=0;i<masks.size();++i){auto pixels=masks[i];if(gray&&i==0)pixels[1]=128;const auto png=sla::PNGRasterEncoder{}(pixels.data(),4,2,1);REQUIRE(png.size()>0);archive.add_entry("pws_source0000"+std::to_string(i)+".png",png.data(),png.size());}archive.finalize();
    };
    write_source(pws_source.string(),false,false);
    REQUIRE(export_pws_v1_with_template(pws_source.string(),path.string(),pws_output.string()));
    const auto converted=inspect_pws_v1(pws_output.string());REQUIRE(converted.raster.layer_count==2);CHECK(converted.raster.plane_count==1);
    for(size_t i=0;i<2;++i){const auto image=read_pws_v1_layer(pws_output.string(),converted,i);CHECK(std::equal(image.pixels.begin(),image.pixels.end(),masks[i].begin(),masks[i].end()));CHECK(converted.raster.layers[i].exposure==(i?4.f:60.f));}
    std::ifstream staged_pws(std::filesystem::u8path(pws_output.string()),std::ios::binary);const std::vector<uint8_t> converted_bytes((std::istreambuf_iterator<char>(staged_pws)),std::istreambuf_iterator<char>());staged_pws.close();
    REQUIRE(converted_bytes.size()>=258);CHECK(converted_bytes[172]==255);CHECK(converted_bytes[173]==255);
    for(size_t at:{100u,116u,120u,132u})CHECK(std::all_of(converted_bytes.begin()+at,converted_bytes.begin()+at+4,[](uint8_t b){return b==0;}));
    for(size_t i=0;i<2;++i)CHECK(std::equal(target_fixture.begin()+table+20+i*32+8,target_fixture.begin()+table+20+(i+1)*32,converted_bytes.begin()+table+20+i*32+8));
    std::ifstream original_pws(std::filesystem::u8path(path.string()),std::ios::binary);const std::vector<uint8_t> original_after((std::istreambuf_iterator<char>(original_pws)),std::istreambuf_iterator<char>());original_pws.close();CHECK(original_after==target_fixture);
    CHECK_THROWS(export_pws_v1_with_template(pws_source.string(),path.string(),pws_output.string()));
    CHECK_FALSE(export_pws_v1_with_template(pws_source.string(),path.string(),pws_refused.string(),[](int n){return n<65;}));CHECK_FALSE(boost::filesystem::exists(pws_refused.path()));
    write_source(pws_bad_source.string(),true,false);CHECK_THROWS(export_pws_v1_with_template(pws_bad_source.string(),path.string(),pws_refused.string()));CHECK_FALSE(boost::filesystem::exists(pws_refused.path()));
    std::filesystem::remove(std::filesystem::u8path(pws_bad_source.string()));write_source(pws_bad_source.string(),false,true);CHECK_THROWS(export_pws_v1_with_template(pws_bad_source.string(),path.string(),pws_refused.string()));CHECK_FALSE(boost::filesystem::exists(pws_refused.path()));
    f(88,0.f);save();CHECK_THROWS(export_pws_v1_with_template(pws_source.string(),path.string(),pws_refused.string()));CHECK_FALSE(boost::filesystem::exists(pws_refused.path()));
    bytes=baseline;save();
    bytes[12]=2;save();CHECK_THROWS(inspect_pws_v1(path.string()));bytes[12]=1;
    u(104,4);save();CHECK_THROWS(inspect_pws_v1(path.string()));u(104,1);
    u(156,15);save();CHECK_THROWS(inspect_pws_v1(path.string()));u(156,14);
    bytes[261]=0x85;save();CHECK_THROWS(inspect_pws_v1(path.string()));bytes[261]=0x86;
    u(table+20+32,data);save();CHECK_THROWS(inspect_pws_v1(path.string()));u(table+20+32,data+2);
    bytes.push_back(0);save();CHECK_THROWS(inspect_pws_v1(path.string()));
    // Four original planes are separate exposures, not estimated grayscale.
    bytes.resize(data);u(104,4);
    const std::array<std::vector<uint8_t>,2> encoded{{{8,0x88,0x84,4,2,0x86},{0x88,8,4,0x84,0x82,6}}};
    for(size_t i=0;i<2;++i){const size_t at=table+20+i*32;u(at,uint32_t(bytes.size()));u(at+4,uint32_t(encoded[i].size()));bytes.insert(bytes.end(),encoded[i].begin(),encoded[i].end());}save();
    const auto multi=inspect_pws_v1(path.string());REQUIRE(multi.raster.layer_count==2);REQUIRE(multi.raster.plane_count==4);REQUIRE(multi.raster.layers.size()==8);
    CHECK(multi.raster.black==32);CHECK(multi.raster.white==32);CHECK(multi.raster.gray==0);
    const std::array<std::array<uint8_t,8>,4> first{{{{0,0,0,0,0,0,0,0}},{{255,255,255,255,255,255,255,255}},{{255,255,255,255,0,0,0,0}},{{0,0,255,255,255,255,255,255}}}};
    const std::array<std::array<uint8_t,8>,4> second{{{{255,255,255,255,255,255,255,255}},{{0,0,0,0,0,0,0,0}},{{0,0,0,0,255,255,255,255}},{{255,255,0,0,0,0,0,0}}}};
    for(size_t plane=0;plane<4;++plane){const auto a=read_pws_v1_layer(path.string(),multi,0,plane),b=read_pws_v1_layer(path.string(),multi,1,plane);CHECK(std::equal(a.pixels.begin(),a.pixels.end(),first[plane].begin(),first[plane].end()));CHECK(std::equal(b.pixels.begin(),b.pixels.end(),second[plane].begin(),second[plane].end()));}
    CHECK_THROWS(read_pws_v1_layer(path.string(),multi,0,4));
    ScopedTemporaryFile multi_zip(".zip"),multi_png(".png");std::filesystem::remove(std::filesystem::u8path(multi_zip.string()));std::filesystem::remove(std::filesystem::u8path(multi_png.string()));
    REQUIRE(export_pws_v1_exposure_zip(path.string(),multi,multi_zip.string()));save_pws_v1_layer_png(path.string(),multi,1,multi_png.string(),3);CHECK(std::filesystem::file_size(std::filesystem::u8path(multi_png.string()))>0);
    bytes[data]=9;save();CHECK_THROWS(inspect_pws_v1(path.string()));bytes[data]=8;
    u(104,2);save();CHECK_THROWS(inspect_pws_v1(path.string()));u(104,8);save();CHECK_THROWS(inspect_pws_v1(path.string()));u(104,3);save();CHECK_THROWS(inspect_pws_v1(path.string()));
}

TEST_CASE("PW0 v1 direct four-bit original masks distinguish raw and stored-checksum variants", "[Model][SLA]")
{
    constexpr uint32_t table=174,data=258;
    std::vector<uint8_t> header(data,0);auto u=[](std::vector<uint8_t>& b,size_t at,uint32_t v){for(size_t i=0;i<4;++i)b[at+i]=uint8_t(v>>(8*i));};
    auto f=[&](size_t at,float v){uint32_t b=0;std::memcpy(&b,&v,4);u(header,at,b);};
    auto mark=[&](size_t at,const char* name){std::copy(name,name+std::strlen(name),header.begin()+at);};
    mark(0,"ANYCUBIC");u(header,12,1);u(header,16,4);u(header,20,48);u(header,28,144);u(header,36,table);u(header,44,data);
    mark(48,"HEADER");u(header,60,80);f(64,1000.f);f(68,.05f);f(72,4.f);f(76,1.f);f(80,60.f);f(84,1.f);f(88,6.f);f(92,3.f);f(96,3.f);u(header,104,1);u(header,108,4);u(header,112,2);
    mark(144,"PREVIEW");u(header,156,14);u(header,160,1);u(header,164,'*');u(header,168,1);
    mark(table,"LAYERDEF");u(header,table+12,68);u(header,table+16,2);
    for(size_t i=0;i<2;++i){const size_t at=table+20+i*32;f(at+8,6.f);f(at+12,3.f);f(at+16,i?4.f:60.f);}
    const std::array<std::vector<uint8_t>,2> raw{{{0x00,2,0x83,0xf0,3},{0xf0,2,0x14,0x00,2}}};
    const std::array<std::vector<uint8_t>,2> checked{{{0x00,2,0x83,0xf0,3,0x6b,0x41},{0xf0,2,0x14,0x00,2,0x00,0x01}}};
    auto write_variant=[&](const std::string& path,const std::array<std::vector<uint8_t>,2>& layers){auto b=header;for(size_t i=0;i<2;++i){size_t at=table+20+i*32;u(b,at,uint32_t(b.size()));u(b,at+4,uint32_t(layers[i].size()));b.insert(b.end(),layers[i].begin(),layers[i].end());}std::ofstream out(std::filesystem::u8path(path),std::ios::binary);out.write(reinterpret_cast<const char*>(b.data()),b.size());REQUIRE(bool(out));return b;};
    ScopedTemporaryFile path(".pw0");const auto bytes=write_variant(path.string(),raw);const auto r=inspect_pw0_v1(path.string());
    REQUIRE(r.pw0);CHECK(r.raster.layer_count==2);CHECK(r.raster.plane_count==1);CHECK(r.reported_aa==1);CHECK(r.checksum_layers==0);CHECK(r.raster.black==4);CHECK(r.raster.gray==7);CHECK(r.raster.white==5);CHECK(std::isnan(r.raster.layers[0].z));
    const std::vector<uint8_t> first{0,0,136,136,136,255,255,255},second{255,255,17,17,17,17,0,0};
    CHECK(read_pw0_v1_layer(path.string(),r,0).pixels==first);CHECK(read_pw0_v1_layer(path.string(),r,1).pixels==second);
    CHECK_THROWS(read_pws_v1_layer(path.string(),r,0));CHECK_THROWS(inspect_pws_v1(path.string()));
    ScopedTemporaryFile png(".png"),zip(".zip");std::filesystem::remove(std::filesystem::u8path(png.string()));std::filesystem::remove(std::filesystem::u8path(zip.string()));
    save_pw0_v1_layer_png(path.string(),r,1,png.string());REQUIRE(export_pw0_v1_exposure_zip(path.string(),r,zip.string()));
    std::ifstream in(std::filesystem::u8path(path.string()),std::ios::binary);const std::vector<uint8_t> unchanged((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());in.close();CHECK(unchanged==bytes);
    const auto crc_template=write_variant(path.string(),checked);const auto crc=inspect_pw0_v1(path.string());CHECK(crc.checksum_layers==2);CHECK(read_pw0_v1_layer(path.string(),crc,0).pixels==first);CHECK(read_pw0_v1_layer(path.string(),crc,1).pixels==second);
    // Matching user-target conversion retains the original checksum variant
    // and every exactly representable level without any pixel quantization.
    const std::array<std::array<uint8_t,8>,2> masks{{{{0,17,34,51,68,85,102,119}},{{136,153,170,187,204,221,238,255}}}};
    ScopedTemporaryFile source(".sl1"),bad_source(".sl1"),out_crc(".pw0"),out_raw(".pw0"),refused(".pw0");
    auto write_source=[&](const std::string& filename,bool lossy,bool mirrored){
        Zipper zip(filename,Zipper::NO_COMPRESSION);zip.add_entry("config.ini");zip<<"jobDir = pw0_source\nnumFast = 1\nnumSlow = 1\nlayerHeight = 0.05\nexpTime = 4\nexpTimeFirst = 60\n";
        zip.add_entry("prusaslicer.ini");zip<<"display_pixels_x = 4\ndisplay_pixels_y = 2\ndisplay_width = 4\ndisplay_height = 2\ndisplay_orientation = landscape\ndisplay_mirror_x = "<<(mirrored?1:0)<<"\ndisplay_mirror_y = 0\nlayer_height = 0.05\ninitial_layer_height = 0.05\nexposure_time = 4\ninitial_exposure_time = 60\n";
        for(size_t i=0;i<masks.size();++i){auto pixels=masks[i];if(lossy&&i==0)pixels[1]=16;const auto png=sla::PNGRasterEncoder{}(pixels.data(),4,2,1);REQUIRE(png.size()>0);zip.add_entry("pw0_source0000"+std::to_string(i)+".png",png.data(),png.size());}zip.finalize();
    };
    write_source(source.string(),false,false);REQUIRE(export_pw0_v1_with_template(source.string(),path.string(),out_crc.string()));
    const auto converted_crc=inspect_pw0_v1(out_crc.string());CHECK(converted_crc.checksum_layers==2);CHECK(converted_crc.raster.black==1);CHECK(converted_crc.raster.gray==14);CHECK(converted_crc.raster.white==1);
    for(size_t i=0;i<2;++i){const auto image=read_pw0_v1_layer(out_crc.string(),converted_crc,i);CHECK(std::equal(image.pixels.begin(),image.pixels.end(),masks[i].begin(),masks[i].end()));}
    std::ifstream crc_source(std::filesystem::u8path(path.string()),std::ios::binary);const std::vector<uint8_t> crc_unchanged((std::istreambuf_iterator<char>(crc_source)),std::istreambuf_iterator<char>());crc_source.close();CHECK(crc_unchanged==crc_template);
    write_variant(path.string(),raw);REQUIRE(export_pw0_v1_with_template(source.string(),path.string(),out_raw.string()));const auto converted_raw=inspect_pw0_v1(out_raw.string());CHECK(converted_raw.checksum_layers==0);CHECK(converted_raw.raster.gray==14);
    for(size_t i=0;i<2;++i){const auto image=read_pw0_v1_layer(out_raw.string(),converted_raw,i);CHECK(std::equal(image.pixels.begin(),image.pixels.end(),masks[i].begin(),masks[i].end()));}
    std::ifstream output(std::filesystem::u8path(out_raw.string()),std::ios::binary);const std::vector<uint8_t> converted_bytes((std::istreambuf_iterator<char>(output)),std::istreambuf_iterator<char>());output.close();REQUIRE(converted_bytes.size()>=258);CHECK(converted_bytes[172]==0x7d);CHECK(converted_bytes[173]==0xef);
    CHECK_THROWS(export_pw0_v1_with_template(source.string(),path.string(),out_raw.string()));CHECK_FALSE(export_pw0_v1_with_template(source.string(),path.string(),refused.string(),[](int n){return n<65;}));CHECK_FALSE(boost::filesystem::exists(refused.path()));
    write_source(bad_source.string(),true,false);CHECK_THROWS(export_pw0_v1_with_template(bad_source.string(),path.string(),refused.string()));CHECK_FALSE(boost::filesystem::exists(refused.path()));
    std::filesystem::remove(std::filesystem::u8path(bad_source.string()));write_source(bad_source.string(),false,true);CHECK_THROWS(export_pw0_v1_with_template(bad_source.string(),path.string(),refused.string()));CHECK_FALSE(boost::filesystem::exists(refused.path()));
    auto bad=checked;bad[0].back()^=1;write_variant(path.string(),bad);CHECK_THROWS(inspect_pw0_v1(path.string()));
    bad=checked;bad[0]=raw[0];write_variant(path.string(),bad);CHECK_THROWS(inspect_pw0_v1(path.string()));
    bad=raw;bad[0].push_back(0);write_variant(path.string(),bad);CHECK_THROWS(inspect_pw0_v1(path.string()));
    bad=raw;bad[0][1]=9;write_variant(path.string(),bad);CHECK_THROWS(inspect_pw0_v1(path.string()));
}

TEST_CASE("SLA planar cavity path verifies true original entry and shell exit in 3D", "[Model][SLA]")
{
    TriangleMesh original=make_cube(10,10,10),shell=original;
    TriangleMesh inner=make_cube(6,6,6);inner.translate(2.f,2.f,2.f);
    for(auto& face:inner.its.indices)std::swap(face[1],face[2]);its_merge(shell.its,inner.its);
    SLACavityWallPath path;path.valid=true;path.exterior_boundary=Vec2d(0.,5.);path.cavity_boundary=Vec2d(2.,5.);path.material_length_mm=2.;
    const auto verified=verify_sla_cavity_wall_ray(original,shell,path,5.);
    REQUIRE(verified.evaluated);REQUIRE(verified.valid);CHECK(verified.axis_eligible);CHECK(verified.wall_mm==Catch::Approx(2.));CHECK(verified.angle_deg==Catch::Approx(0.).margin(.001));
    CHECK((verified.entry-Vec3d(0.,5.,5.)).norm()<1.e-5);CHECK((verified.exit-Vec3d(2.,5.,5.)).norm()<1.e-5);
    CHECK(verified.original_hits==1);CHECK(verified.shell_hits==2);CHECK(verified.outward_normal.dot(verified.inward_axis)==Catch::Approx(-1.));
    const auto bore=verify_sla_cavity_bore_rays(original,shell,verified,2.);
    REQUIRE(bore.evaluated);REQUIRE(bore.valid);CHECK(bore.rays_expected==49);CHECK(bore.rays_valid==49);
    CHECK(bore.minimum_wall_mm==Catch::Approx(2.));CHECK(bore.maximum_wall_mm==Catch::Approx(2.));CHECK(bore.required_depth_mm==Catch::Approx(2.2));CHECK(bore.outer_extension_mm==Catch::Approx(.2));
    const auto wire=sla_bore_candidate_wireframe(verified,bore);
    REQUIRE(wire.size()==194);CHECK((wire[192]-Vec3d(-.2,5.,5.)).norm()<.001);CHECK((wire[193]-Vec3d(2.2,5.,5.)).norm()<.001);
    for(size_t k=0;k<32;++k){const auto a=wire[6*k],b=wire[6*k+2];CHECK(std::abs(a.x()+.2)<.001);CHECK(std::abs(b.x()-2.2)<.001);CHECK((a-wire[192]).norm()==Catch::Approx(1.));CHECK((b-wire[193]).norm()==Catch::Approx(1.));}
    auto absent=bore;absent.valid=false;CHECK(sla_bore_candidate_wireframe(verified,absent).empty());
    const auto solid=review_sla_bore_solid(shell,verified,bore);
    REQUIRE(solid.evaluated);REQUIRE(solid.valid);CHECK(solid.outer_cap_clear);CHECK(solid.inner_cap_clear);
    CHECK(solid.inscribed_material_mm3<2.*PI);CHECK(solid.inscribed_material_mm3>6.1);
    CHECK(solid.circumscribed_material_mm3>2.*PI);CHECK(solid.circumscribed_material_mm3<6.5);
    CHECK(solid.outer_cap_overlap_mm3==0.);CHECK(solid.inner_cap_overlap_mm3==0.);
    TriangleMesh cap_obstacle=make_cube(.12,.25,.25);cap_obstacle.translate(2.14f,4.875f,4.875f);
    TriangleMesh obstructed=shell;its_merge(obstructed.its,cap_obstacle.its);
    const auto cap_blocked=review_sla_bore_solid(obstructed,verified,bore);
    REQUIRE(cap_blocked.valid);CHECK(cap_blocked.outer_cap_clear);CHECK_FALSE(cap_blocked.inner_cap_clear);CHECK(cap_blocked.inner_cap_overlap_mm3>0.);
    CHECK_FALSE(review_sla_bore_solid(TriangleMesh{},verified,bore).evaluated);
    TriangleMesh open=shell;open.its.indices.pop_back();
    const auto invalid_solid=review_sla_bore_solid(open,verified,bore);CHECK(invalid_solid.evaluated);CHECK_FALSE(invalid_solid.valid);
    const auto disabled=review_sla_bore_clearance(verified,bore,false,nullptr,false,nullptr);
    REQUIRE(disabled.evaluated);CHECK(disabled.clear);CHECK(disabled.support.status==SLABoreObstacleStatus::Disabled);CHECK(disabled.pad.status==SLABoreObstacleStatus::Disabled);
    TriangleMesh obstacle=make_cube(.5,.5,.5);obstacle.translate(-.15f,4.75f,4.75f);
    const auto blocked=review_sla_bore_clearance(verified,bore,true,&obstacle,false,nullptr);
    REQUIRE(blocked.evaluated);CHECK_FALSE(blocked.clear);CHECK(blocked.support.exact_attempted);CHECK(blocked.support.status==SLABoreObstacleStatus::EnvelopeOverlap);CHECK(blocked.support.overlap_mm3>0.);
    TriangleMesh far=make_cube(1,1,1);far.translate(-2.f,8.f,8.f);
    const auto separated=review_sla_bore_clearance(verified,bore,true,&far,true,&far);
    CHECK(separated.clear);CHECK(separated.support.status==SLABoreObstacleStatus::Separated);CHECK_FALSE(separated.support.exact_attempted);
    TriangleMesh corner=make_cube(.05,.05,.05);corner.translate(.5f,5.9f,5.9f);
    const auto exact_clear=review_sla_bore_clearance(verified,bore,true,&corner,false,nullptr);
    CHECK(exact_clear.clear);CHECK(exact_clear.support.exact_attempted);CHECK(exact_clear.support.status==SLABoreObstacleStatus::Separated);
    const auto unavailable=review_sla_bore_clearance(verified,bore,true,nullptr,true,&obstacle);
    CHECK_FALSE(unavailable.clear);CHECK(unavailable.support.status==SLABoreObstacleStatus::Unavailable);CHECK(unavailable.pad.status==SLABoreObstacleStatus::EnvelopeOverlap);
    TriangleMesh broken=obstacle;broken.its.indices.front()[0]=-1;
    const auto invalid_support=review_sla_bore_clearance(verified,bore,true,&broken,false,nullptr);
    CHECK_FALSE(invalid_support.clear);CHECK(invalid_support.support.status==SLABoreObstacleStatus::Unverified);
    const auto too_wide=verify_sla_cavity_bore_rays(original,shell,verified,8.);CHECK(too_wide.evaluated);CHECK_FALSE(too_wide.valid);
    CHECK_FALSE(verify_sla_cavity_bore_rays(original,shell,verified,.1).evaluated);
    CHECK_FALSE(verify_sla_cavity_bore_rays(original,shell,verified,std::numeric_limits<double>::infinity()).evaluated);

    auto shifted=path;shifted.exterior_boundary=Vec2d(.4,5.);shifted.material_length_mm=1.6;
    CHECK_FALSE(verify_sla_cavity_wall_ray(original,shell,shifted,5.).valid);
    CHECK_FALSE(verify_sla_cavity_wall_ray(original,original,path,5.).valid);
    TriangleMesh shifted_source=original;shifted_source.translate(.4f,0.f,0.f);CHECK_FALSE(verify_sla_cavity_wall_ray(shifted_source,shell,path,5.).valid);
    CHECK(verify_sla_cavity_wall_ray(original,TriangleMesh{},path,5.).geometry_unavailable);
    CHECK_FALSE(verify_sla_cavity_wall_ray(original,shell,path,0.).valid);
}

TEST_CASE("Native branching ground adapter meshes real heads and rejects obstructed routes atomically", "[Model][SLA]")
{
    auto body=make_cube(20.,20.,4.);
    body.translate(0.,0.,10.);
    sla::SupportTreeConfig cfg;
    cfg.object_elevation_mm=10.;cfg.base_radius_mm=1.5;cfg.base_height_mm=1.;
    cfg.pillar_widening_factor=.5;cfg.max_bridge_length_mm=10.;
    const ExPolygons bed{ExPolygon(Polygon(Points{Point(scaled(-10.),scaled(-10.)),Point(scaled(30.),scaled(-10.)),Point(scaled(30.),scaled(30.)),Point(scaled(-10.),scaled(30.))}))};
    auto prepare=[](sla::SupportTreeBuilder& b){
        b.ground_level=0.;
        b.add_head(0,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(7.,10.,10.));
        b.add_head(1,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(13.,10.,10.));
    };
    sla::SupportTreeBuilder builder;
    prepare(builder);
    const auto result=sla::build_ground_branching_supports(builder,sla::IndexedMesh(body.its),cfg,bed);
    REQUIRE(result.complete);CHECK(result.heads==2);CHECK(result.branches==2);CHECK(result.junctions==1);CHECK(result.pillars==1);CHECK(result.detours==0);
    REQUIRE(builder.diffbridges().size()==2);REQUIRE(builder.pillars().size()==1);
    CHECK(builder.heads().size()==2);
    CHECK(builder.diffbridges()[0].endp.isApprox(builder.diffbridges()[1].endp,1.e-5));
    CHECK(builder.pillars().front().endpt.z()==Catch::Approx(0.));
    REQUIRE_FALSE(builder.merge_and_cleanup().indices.empty());
    const auto physical=builder.support_solid_display();
    CHECK(physical.evaluated);CHECK(physical.complete_match);
    CHECK(physical.components[size_t(sla::SupportSolidClass::TaperedBridge)]==2);
    CHECK(physical.components[size_t(sla::SupportSolidClass::Pillar)]==1);
    CHECK(physical.components[size_t(sla::SupportSolidClass::Junction)]==1);
    CHECK(physical.components[size_t(sla::SupportSolidClass::Base)]==1);
    const auto clear_body=body;
    // A small real obstruction lies under the native Y root. The remaining
    // bed is available, so require a genuine downward detour, not a dropped
    // contact or an invented direct pillar through the obstruction.
    auto dogleg_body=clear_body;dogleg_body.translate(0.,0.,5.);
    auto small_obstruction=make_cube(1.,1.,1.);
    small_obstruction.translate(9.5,9.5,1.5);its_merge(dogleg_body.its,small_obstruction.its);
    sla::SupportTreeBuilder detoured;prepare(detoured);
    detoured.head(0).pos.z()+=5.;detoured.head(1).pos.z()+=5.;
    const sla::IndexedMesh dogleg_model(dogleg_body.its);
    // Demonstrate that the physical fixture really has a clear route with
    // the same conservative native envelope, rather than assuming a short
    // root has enough clearance above the obstruction and pedestal.
    const auto merge=branchingtree::find_merge_pt(detoured.head(0).junction_point().cast<float>(),
        detoured.head(1).junction_point().cast<float>(),float(cfg.bridge_slope));
    REQUIRE(merge);
    const Vec3d upper=merge->cast<double>(),direct_floor(upper.x(),upper.y(),0.);
    const Vec3d clear_top=upper+Vec3d(4.,0.,-4.),clear_floor(clear_top.x(),clear_top.y(),0.);
    const double root_radius=.5+.05*cfg.pillar_widening_factor*(upper-detoured.head(0).junction_point()).norm();
    const double away_radius=root_radius+.05*cfg.pillar_widening_factor*(clear_top-upper).norm();
    CHECK_FALSE(sla::crossbrace_envelope_clear(dogleg_model,upper,direct_floor,root_radius,cfg.safety_distance_mm));
    REQUIRE(sla::crossbrace_envelope_clear(dogleg_model,upper,clear_top,away_radius,cfg.safety_distance_mm));
    REQUIRE(sla::crossbrace_envelope_clear(dogleg_model,clear_top,clear_floor,away_radius,cfg.safety_distance_mm));
    REQUIRE(sla::pedestal_envelope_clear(dogleg_model,clear_floor,cfg.base_radius_mm,cfg.base_height_mm,cfg.pillar_base_safety_distance_mm));
    const auto detour=sla::build_ground_branching_supports(detoured,dogleg_model,cfg,bed);
    REQUIRE(detour.complete);CHECK(detour.heads==2);CHECK(detour.detours==1);CHECK(detour.branches==3);
    REQUIRE(detoured.pillars().size()==1);REQUIRE(detoured.diffbridges().size()==3);
    const auto& floor=detoured.pillars().front().endpt;
    CHECK((floor.head<2>()-Vec2d(10.,10.)).norm()>1.);
    for(const auto& rod:detoured.diffbridges())
        CHECK(sla::crossbrace_envelope_clear(sla::IndexedMesh(dogleg_body.its),rod.startp,rod.endp,std::max(rod.r,rod.end_r),cfg.safety_distance_mm));
    REQUIRE_FALSE(detoured.merge_and_cleanup().indices.empty());
    const auto detour_mesh=detoured.support_solid_display();
    CHECK(detour_mesh.complete_match);CHECK(detour_mesh.components[size_t(sla::SupportSolidClass::TaperedBridge)]==3);
    auto obstruction=make_cube(20.,20.,2.);obstruction.translate(0.,0.,2.);
    its_merge(body.its,obstruction.its);
    sla::SupportTreeBuilder blocked;prepare(blocked);
    const auto rejected=sla::build_ground_branching_supports(blocked,sla::IndexedMesh(body.its),cfg,bed);
    CHECK_FALSE(rejected.complete);CHECK(blocked.heads().size()==2);CHECK(blocked.pillars().empty());CHECK(blocked.diffbridges().empty());
    const ExPolygons tiny{ExPolygon(Polygon(Points{Point(0,0),Point(scaled(1.),0),Point(scaled(1.),scaled(1.)),Point(0,scaled(1.))}))};
    sla::SupportTreeBuilder outside;prepare(outside);
    CHECK_FALSE(sla::build_ground_branching_supports(outside,sla::IndexedMesh(clear_body.its),cfg,tiny).complete);
    CHECK(outside.pillars().empty());CHECK(outside.diffbridges().empty());
}

TEST_CASE("Native branching model anchors honor real surface and geometric weight limit", "[Model][SLA]")
{
    auto elevated=make_cube(20.,20.,4.);elevated.translate(0.,0.,12.);
    auto platform=make_cube(20.,20.,1.);platform.translate(0.,0.,1.);
    its_merge(elevated.its,platform.its);
    sla::IndexedMesh model(elevated.its);
    sla::SupportTreeConfig cfg;cfg.object_elevation_mm=10.;cfg.max_bridge_length_mm=10.;
    cfg.base_radius_mm=1.5;cfg.base_height_mm=1.;cfg.head_penetration_mm=.3;cfg.pillar_widening_factor=.5;
    const ExPolygons bed{ExPolygon(Polygon(Points{Point(scaled(-10.),scaled(-10.)),Point(scaled(30.),scaled(-10.)),Point(scaled(30.),scaled(30.)),Point(scaled(-10.),scaled(30.))}))};
    auto prepare=[](sla::SupportTreeBuilder& b){
        b.ground_level=0.;
        b.add_head(0,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(8.,10.,12.));
        b.add_head(1,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(12.,10.,12.));
    };
    // The full mixed surface search may legitimately produce separate model
    // roots instead of one shared root. Verify actual native geometry and
    // route completeness, not a rigid topology assumption for this strategy.
    sla::SupportTreeBuilder sampled;prepare(sampled);
    const auto mixed=sla::build_branching_supports(sampled,model,cfg,bed,20.);
    REQUIRE(mixed.complete);CHECK(mixed.heads==2);CHECK(mixed.anchors>=1);CHECK(mixed.anchors<=2);CHECK(mixed.pillars==0);
    REQUIRE_FALSE(sampled.merge_and_cleanup().indices.empty());
    const auto mixed_mesh=sampled.support_solid_display();REQUIRE(mixed_mesh.complete_match);
    CHECK(mixed_mesh.components[size_t(sla::SupportSolidClass::Anchor)]==mixed.anchors);
    CHECK(mixed_mesh.components[size_t(sla::SupportSolidClass::TaperedBridge)]==mixed.branches);
    // In the real ground-first/direct-ray fallback strategy the two native
    // leafs merge before the obstructed ground route is attempted. This
    // deterministically exercises a weighted Y subtree and a genuine anchor.
    sla::SupportTreeBuilder anchored;prepare(anchored);
    for(const auto& head:anchored.heads()){CHECK(head.dir.norm()==Catch::Approx(1.));CHECK(model.squared_distance(head.pos)<1.e-8);}
    const auto jp0=anchored.head(0).junction_point(),jp1=anchored.head(1).junction_point();
    const auto junction=branchingtree::find_merge_pt(jp0.cast<float>(),jp1.cast<float>(),float(cfg.bridge_slope));
    REQUIRE(junction);
    const Vec3d actual_root=junction->cast<double>(),actual_floor(actual_root.x(),actual_root.y(),0.);
    const double root_r=.5+.05*cfg.pillar_widening_factor*std::max((jp0-actual_root).norm(),(jp1-actual_root).norm());
    REQUIRE(sla::crossbrace_envelope_clear(model,jp0,actual_root,root_r,cfg.safety_distance_mm));
    REQUIRE(sla::crossbrace_envelope_clear(model,jp1,actual_root,root_r,cfg.safety_distance_mm));
    CHECK_FALSE(sla::crossbrace_envelope_clear(model,actual_root,actual_floor,root_r,cfg.safety_distance_mm));
    const auto result=sla::build_branching_supports(anchored,model,cfg,bed,20.,false);
    REQUIRE(result.complete);CHECK(result.heads==2);CHECK(result.anchors==1);CHECK(result.pillars==0);CHECK(result.branches==3);
    REQUIRE(anchored.diffbridges().size()==3);
    for(const auto& rod:anchored.diffbridges())
        CHECK(sla::crossbrace_envelope_clear(model,rod.startp,rod.endp,std::max(rod.r,rod.end_r),cfg.safety_distance_mm));
    REQUIRE_FALSE(anchored.merge_and_cleanup().indices.empty());
    const auto actual=anchored.support_solid_display();REQUIRE(actual.complete_match);
    CHECK(actual.components[size_t(sla::SupportSolidClass::Anchor)]==1);
    CHECK(actual.components[size_t(sla::SupportSolidClass::Pillar)]==0);
    CHECK(actual.components[size_t(sla::SupportSolidClass::TaperedBridge)]==3);
    sla::SupportTreeBuilder too_heavy;prepare(too_heavy);
    CHECK_FALSE(sla::build_branching_supports(too_heavy,model,cfg,bed,0.,false).complete);
    CHECK(too_heavy.diffbridges().empty());CHECK(too_heavy.pillars().empty());CHECK(too_heavy.heads().size()==2);
    sla::SupportTreeBuilder malformed;prepare(malformed);malformed.head(1).dir=Vec3d(12.,10.,12.);
    CHECK_FALSE(sla::build_branching_supports(malformed,model,cfg,bed,20.).complete);
    CHECK(malformed.diffbridges().empty());CHECK(malformed.pillars().empty());
    sla::SupportTreeBuilder detached;prepare(detached);detached.head(1).pos.z()+=1.;
    CHECK_FALSE(sla::build_branching_supports(detached,model,cfg,bed,20.).complete);
    CHECK(detached.diffbridges().empty());CHECK(detached.pillars().empty());
    cfg.ground_facing_only=true;
    sla::SupportTreeBuilder ground_only;prepare(ground_only);
    CHECK_FALSE(sla::build_branching_supports(ground_only,model,cfg,bed,20.).complete);
    CHECK(ground_only.diffbridges().empty());CHECK(ground_only.pillars().empty());
}

TEST_CASE("Native branching zero elevation respects embedded pad ground and actual model side clearance", "[Model][SLA]")
{
    auto roof=make_cube(20.,20.,4.);roof.translate(0.,0.,10.);
    const auto wall=make_cube(4.,20.,11.);
    const auto solid=MeshBoolean::sla_validated_boolean(roof,wall,MeshBoolean::SLABooleanOperation::Union);
    REQUIRE(solid.valid);REQUIRE_FALSE(solid.empty);CHECK(its_num_open_edges(solid.mesh)==0);
    // The validated Boolean API returns its common centered operand
    // frame. Restore that exact physical origin before constructing the
    // printer-space support fixture or asserting the actual pad plane.
    auto physical=solid.mesh;const Vec3d origin=roof.bounding_box().center();
    for(auto& v:physical.vertices)v=(v.cast<double>()+origin).cast<float>();
    CHECK(bounding_box(physical).min.z()==Catch::Approx(0.));
    sla::IndexedMesh model(physical);model.ground_level_offset(.8);
    CHECK(model.ground_level()==Catch::Approx(.8));
    sla::SupportTreeConfig cfg;cfg.object_elevation_mm=0.;cfg.base_radius_mm=1.5;cfg.base_height_mm=1.;
    cfg.pillar_base_safety_distance_mm=.6;cfg.max_bridge_length_mm=10.;cfg.ground_facing_only=true;
    const ExPolygons bed{ExPolygon(Polygon(Points{Point(scaled(-10.),scaled(-10.)),Point(scaled(30.),scaled(-10.)),Point(scaled(30.),scaled(30.)),Point(scaled(-10.),scaled(30.))}))};
    auto prepare=[&](sla::SupportTreeBuilder& b){
        b.ground_level=model.ground_level();
        b.add_head(0,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(5.2,10.,10.));
        b.add_head(1,.5,.2,1.,.3,Vec3d(0.,0.,-1.),Vec3d(6.4,10.,10.));
    };
    sla::SupportTreeBuilder tree;prepare(tree);
    for(const auto& head:tree.heads()){REQUIRE(head.dir.norm()==Catch::Approx(1.));REQUIRE(model.squared_distance(head.pos)<1.e-8);}
    const auto root=branchingtree::find_merge_pt(tree.head(0).junction_point().cast<float>(),
             tree.head(1).junction_point().cast<float>(),float(cfg.bridge_slope));REQUIRE(root);
    const Vec3d old_foot(root->x(),root->y(),model.ground_level());
    CHECK_FALSE(sla::pedestal_envelope_clear(model,old_foot,cfg.base_radius_mm,cfg.base_height_mm,cfg.pillar_base_safety_distance_mm));
    const auto result=sla::build_ground_branching_supports(tree,model,cfg,bed);
    REQUIRE(result.complete);CHECK(result.heads==2);CHECK(result.detours==1);CHECK(result.pillars==1);CHECK(result.branches==3);
    REQUIRE(tree.pillars().size()==1);
    const auto& floor=tree.pillars().front().endpt;
    CHECK(floor.z()==Catch::Approx(.8));CHECK_FALSE(floor.isApprox(old_foot,1.e-5));
    CHECK(sla::pedestal_envelope_clear(model,floor,cfg.base_radius_mm,cfg.base_height_mm,cfg.pillar_base_safety_distance_mm));
    REQUIRE_FALSE(tree.merge_and_cleanup().indices.empty());
    const auto display=tree.support_solid_display();REQUIRE(display.complete_match);
    CHECK(display.components[size_t(sla::SupportSolidClass::TaperedBridge)]==3);
    CHECK(display.components[size_t(sla::SupportSolidClass::Base)]==1);
    sla::SupportTreeBuilder mismatched;prepare(mismatched);mismatched.ground_level=0.;
    CHECK_FALSE(sla::build_ground_branching_supports(mismatched,model,cfg,bed).complete);
    CHECK(mismatched.pillars().empty());CHECK(mismatched.diffbridges().empty());
}

TEST_CASE("Native SLA branching object profile selects real support tree and independent physical settings", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(20.,20.,4.),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    object->sla_support_points={sla::SupportPoint(Vec3f(7,10,0),.2f),sla::SupportPoint(Vec3f(13,10,0),.2f)};
    object->sla_points_status=sla::PointsStatus::UserModified;
    auto& oc=object->config;
    oc.set_key_value("support_tree_type",new ConfigOptionEnum<SLASupportTreeType>(slastBranching));
    oc.set_key_value("support_max_weight_on_model",new ConfigOptionFloat(11.));
    oc.set_key_value("branchingsupport_head_front_diameter",new ConfigOptionFloat(.4));
    oc.set_key_value("branchingsupport_head_penetration",new ConfigOptionFloat(.3));
    oc.set_key_value("branchingsupport_head_width",new ConfigOptionFloat(1.));
    oc.set_key_value("branchingsupport_pillar_diameter",new ConfigOptionFloat(1.));
    oc.set_key_value("branchingsupport_small_pillar_diameter_percent",new ConfigOptionPercent(50));
    oc.set_key_value("branchingsupport_max_bridges_on_pillar",new ConfigOptionInt(2));
    oc.set_key_value("branchingsupport_pillar_connection_mode",new ConfigOptionEnum<SLAPillarConnectionMode>(slapcmCross));
    oc.set_key_value("branchingsupport_buildplate_only",new ConfigOptionBool(true));
    oc.set_key_value("branchingsupport_max_weight_on_model",new ConfigOptionFloat(20.));
    oc.set_key_value("branchingsupport_pillar_widening_factor",new ConfigOptionFloat(.5));
    oc.set_key_value("branchingsupport_base_diameter",new ConfigOptionFloat(3.));
    oc.set_key_value("branchingsupport_base_height",new ConfigOptionFloat(1.));
    oc.set_key_value("branchingsupport_base_safety_distance",new ConfigOptionFloat(.5));
    oc.set_key_value("branchingsupport_critical_angle",new ConfigOptionFloat(45.));
    oc.set_key_value("branchingsupport_max_bridge_length",new ConfigOptionFloat(10.));
    oc.set_key_value("branchingsupport_max_pillar_link_distance",new ConfigOptionFloat(0.));
    oc.set_key_value("branchingsupport_object_elevation",new ConfigOptionFloat(10.));
    oc.set_key_value("support_object_elevation",new ConfigOptionFloat(5.));
    oc.set_key_value("support_head_front_diameter",new ConfigOptionFloat(.6));
    oc.set_key_value("supports_enable",new ConfigOptionBool(true));
    oc.set_key_value("pad_enable",new ConfigOptionBool(false));
    oc.set_key_value("hollowing_enable",new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=120.;options.display_height.value=80.;
    options.display_pixels_x.value=240;options.display_pixels_y.value=160;options.display_orientation.value=sladoLandscape;
    options.display_mirror_x.value=false;options.display_mirror_y.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&](){
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        PrintBase::TaskParams task;task.to_object_step=slaposSupportTree;print.set_task(task);print.process();print.finalize();
        REQUIRE(print.objects().size()==1);REQUIRE(print.is_step_done(slaposSupportTree));
        auto* po=print.objects().front();REQUIRE_FALSE(po->support_mesh().empty());
        const auto display=po->support_solid_display();REQUIRE(display.complete_match);
        return display;
    };
    const auto branched=process();const auto& cfg=print.objects().front()->config();
    CHECK(sla_branching_tree_selected(cfg));CHECK(sla_support_head_front_diameter(cfg)==Catch::Approx(.4));
    CHECK(sla_support_object_elevation(cfg)==Catch::Approx(10.));CHECK(print.objects().front()->get_elevation()==Catch::Approx(10.));
    const auto mapped=make_support_cfg(cfg);CHECK(mapped.native_branching_tree);CHECK(mapped.head_front_radius_mm==Catch::Approx(.2));
    CHECK(mapped.head_penetration_mm==Catch::Approx(.3));CHECK(mapped.head_width_mm==Catch::Approx(1.));CHECK(mapped.head_back_radius_mm==Catch::Approx(.5));
    CHECK(mapped.head_fallback_radius_mm==Catch::Approx(.25));CHECK(mapped.max_bridges_on_pillar==2);
    CHECK(mapped.pillar_connection_mode==sla::PillarConnectionMode::cross);CHECK(mapped.ground_facing_only);
    CHECK(mapped.max_weight_on_model_support==Catch::Approx(20.));CHECK(mapped.pillar_widening_factor==Catch::Approx(.5));
    CHECK(mapped.base_radius_mm==Catch::Approx(1.5));CHECK(mapped.base_height_mm==Catch::Approx(1.));CHECK(mapped.pillar_base_safety_distance_mm==Catch::Approx(.5));
    CHECK(mapped.bridge_slope==Catch::Approx(PI/4.));CHECK(mapped.max_bridge_length_mm==Catch::Approx(10.));CHECK(mapped.max_pillar_link_distance_mm==Catch::Approx(0.));
    CHECK(branched.components[size_t(sla::SupportSolidClass::TaperedBridge)]==2);
    CHECK(branched.components[size_t(sla::SupportSolidClass::Pillar)]==1);
    CHECK(branched.components[size_t(sla::SupportSolidClass::AutomaticCrossbrace)]==0);
    oc.set_key_value("branchingsupport_max_bridges_on_pillar",new ConfigOptionInt(0));
    oc.set_key_value("branchingsupport_max_pillar_link_distance",new ConfigOptionFloat(10.));
    const auto linked=process();
    CHECK(linked.components[size_t(sla::SupportSolidClass::Pillar)]==2);
    CHECK(linked.components[size_t(sla::SupportSolidClass::AutomaticCrossbrace)]>=2);
    oc.set_key_value("branchingsupport_max_pillar_link_distance",new ConfigOptionFloat(0.));
    const auto unlinked=process();CHECK(unlinked.components[size_t(sla::SupportSolidClass::AutomaticCrossbrace)]==0);
    auto ordinary=print.objects().front()->config();ordinary.support_tree_type.value=slastDefault;
    CHECK_FALSE(sla_branching_tree_selected(ordinary));CHECK(sla_support_head_front_diameter(ordinary)==Catch::Approx(.6));
    CHECK(sla_support_object_elevation(ordinary)==Catch::Approx(5.));CHECK(make_support_cfg(ordinary).max_weight_on_model_support==Catch::Approx(11.));
    ScopedSlic3rTemporaryDir temp("entropy_sla_branching_profile");model.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig config=DynamicPrintConfig::full_print_config();config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    const std::vector<std::string> keys{
        "support_tree_type",
        "support_max_weight_on_model",
        "branchingsupport_head_front_diameter",
        "branchingsupport_head_penetration",
        "branchingsupport_head_width",
        "branchingsupport_pillar_diameter",
        "branchingsupport_small_pillar_diameter_percent",
        "branchingsupport_max_bridges_on_pillar",
        "branchingsupport_pillar_connection_mode",
        "branchingsupport_buildplate_only",
        "branchingsupport_max_weight_on_model",
        "branchingsupport_pillar_widening_factor",
        "branchingsupport_base_diameter",
        "branchingsupport_base_height",
        "branchingsupport_base_safety_distance",
        "branchingsupport_critical_angle",
        "branchingsupport_max_bridge_length",
        "branchingsupport_max_pillar_link_distance",
        "branchingsupport_object_elevation"
    };
    const auto native=(temp.path()/"native-branching.3mf").string();StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&loaded,&ctxt,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(reopened.objects.size()==1);
    const auto legacy=(temp.path()/"legacy-branching.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model old;DynamicPrintConfig old_config;ConfigSubstitutionContext old_ctxt{ForwardCompatibilitySubstitutionRule::Enable};REQUIRE(load_3mf(legacy.c_str(),old_config,old_ctxt,&old,false));
    REQUIRE(old.objects.size()==1);
    for(const auto& key:keys){
        const auto* v=oc.get().option(key),*b=reopened.objects.front()->config.get().option(key),*l=old.objects.front()->config.get().option(key);
        REQUIRE(v);REQUIRE(b);REQUIRE(l);CHECK(b->serialize()==v->serialize());CHECK(l->serialize()==v->serialize());
    }
}

TEST_CASE("Native SLA resin Z exposure compensation intersects real model sections only and preserves material data", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();
    auto mesh=make_cube(10.,10.,4.);
    for(auto& v:mesh.its.vertices)v.x()+=.5f*v.z();
    object->add_volume(TriangleMesh(mesh.its),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
    object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
    object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=120.;options.display_height.value=80.;
    options.display_pixels_x.value=240;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.display_mirror_x.value=false;options.display_mirror_y.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto config=DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options));
    config.set_key_value("zcorrection_layers",new ConfigOptionInt(0));
    auto process=[&](){
        print.apply(model,config);
        PrintBase::TaskParams task;task.to_object_step=slaposObjectSlice;print.set_task(task);print.process();print.finalize();
        REQUIRE(print.objects().size()==1);REQUIRE(print.is_step_done(slaposObjectSlice));
        std::vector<ExPolygons> sections;
        for(const auto& rec:print.objects().front()->get_slice_index()){
            if(rec.get_slice_idx(soModel)==size_t(-1))continue;
            REQUIRE(rec.get_slice_idx(soModel)==sections.size());
            sections.push_back(rec.get_slice(soModel));
        }
        return sections;
    };
    const auto original=process();REQUIRE(original.size()>=5);
    const auto measure=[](const ExPolygons& polys){double a=0.;for(const auto& p:polys)a+=p.area()*SCALING_FACTOR*SCALING_FACTOR;return a;};
    REQUIRE(measure(original.front())>0.);
    config.set_key_value("zcorrection_layers",new ConfigOptionInt(2));
    const auto corrected=process();REQUIRE(corrected.size()==original.size());
    bool reduced=false;
    for(size_t i=0;i<original.size();++i){
        auto reference=original[i];
        for(size_t k=1;k<=std::min(i,size_t(2));++k)reference=intersection_ex(reference,original[i-k]);
        CHECK(measure(corrected[i])==Catch::Approx(measure(reference)).margin(1.e-6));
        CHECK(measure(diff_ex(corrected[i],reference))<1.e-6);
        CHECK(measure(diff_ex(reference,corrected[i]))<1.e-6);
        CHECK(measure(diff_ex(corrected[i],original[i]))<1.e-6);
        reduced|=measure(original[i])-measure(corrected[i])>1.e-3;
    }
    CHECK(reduced);CHECK(measure(corrected.front())==Catch::Approx(measure(original.front())));
    config.set_key_value("zcorrection_layers",new ConfigOptionInt(0));
    const auto restored=process();REQUIRE(restored.size()==original.size());
    for(size_t i=0;i<original.size();++i){
        CHECK(measure(diff_ex(restored[i],original[i]))<1.e-6);
        CHECK(measure(diff_ex(original[i],restored[i]))<1.e-6);
    }
    const auto& keys=Preset::sla_material_options();
    for(const std::string key:{"zcorrection_layers","material_notes","material_uuid"})
        CHECK(std::find(keys.begin(),keys.end(),key)!=keys.end());
    config.set_key_value("zcorrection_layers",new ConfigOptionInt(2));
    config.set_key_value("material_notes",new ConfigOptionString("Resin batch A17\nCalibration notes: geometry only"));
    config.set_key_value("material_uuid",new ConfigOptionString("batch-A17"));
    ScopedSlic3rTemporaryDir temp("entropy_sla_z_compensation");
    const auto legacy=(temp.path()/"resin.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model reopened;DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),loaded,ctxt,&reopened,false));
    REQUIRE(loaded.option<ConfigOptionInt>("zcorrection_layers"));CHECK(loaded.option<ConfigOptionInt>("zcorrection_layers")->value==2);
    for(const std::string key:{"material_notes","material_uuid"}){
        REQUIRE(loaded.option<ConfigOptionString>(key));CHECK(loaded.option<ConfigOptionString>(key)->value==config.option<ConfigOptionString>(key)->value);
    }
    REQUIRE(loaded.option<ConfigOptionEnum<PrinterTechnology>>("printer_technology"));
    CHECK(loaded.option<ConfigOptionEnum<PrinterTechnology>>("printer_technology")->value==ptSLA);

    // Actual native project JSON as well as the limited legacy reader.
    model.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig native_config=DynamicPrintConfig::full_print_config();
    native_config.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    for(const std::string key:{"zcorrection_layers","material_notes","material_uuid"})
        native_config.set_key_value(key,config.option(key)->clone());
    const auto native=(temp.path()/"resin-native.3mf").string();
    StoreParams sp;sp.path=native.c_str();sp.model=&model;sp.config=&native_config;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model native_reopened;native_reopened.set_backup_path((temp.path()/"native-backup").string());
    DynamicPrintConfig native_loaded;ConfigSubstitutionContext nc{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;std::vector<Preset*> presets;ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* p:presets)delete p;});
    bool bbl=false,orca=false;Semver version;
    REQUIRE(load_bbs_3mf(native.c_str(),&native_loaded,&nc,&native_reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    for(const std::string key:{"zcorrection_layers","material_notes","material_uuid"}){
        REQUIRE(native_loaded.option(key));CHECK(native_loaded.option(key)->serialize()==config.option(key)->serialize());
    }

    // An FDM geometry-only legacy file may carry unknown SLA keys but must
    // never switch technology or inject a resin profile.
    auto foreign=config;foreign.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptFFF));
    const auto fdm=(temp.path()/"fdm.3mf").string();REQUIRE(store_3mf(fdm.c_str(),&model,&foreign,false));
    Model fdm_opened;DynamicPrintConfig fdm_loaded;ConfigSubstitutionContext fc{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(fdm.c_str(),fdm_loaded,fc,&fdm_opened,false));
    for(const std::string key:{"zcorrection_layers","material_notes","material_uuid"})CHECK_FALSE(fdm_loaded.has(key));
}

TEST_CASE("Native SLA resin slow and high-viscosity cycle estimates update actual layers without changing exposure geometry", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(10.,10.,4.),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(25.,25.,0.));
    object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
    object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
    object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;options.display_orientation.value=sladoLandscape;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    options.initial_exposure_time.value=20.;options.exposure_time.value=4.;options.faded_layers.value=4;
    options.area_fill.value=50.;options.fast_tilt_time.value=2.;options.slow_tilt_time.value=5.;options.high_viscosity_tilt_time.value=9.;
    auto config=DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options));
    config.set_key_value("material_print_speed",new ConfigOptionEnum<SLAMaterialSpeed>(slamsFast));
    config.set_key_value("high_viscosity_tilt_time",new ConfigOptionFloat(9.));
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&](){
        print.apply(model,config);print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
        REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
        return print.print_report();
    };
    auto saved_profile=[&](){
        ScopedTemporaryFile file(".sl1");
        REQUIRE_NOTHROW(archive.export_print(file.string(),print,"resin_cycle"));
        struct Reader{mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
        REQUIRE(open_zip_reader(&reader.zip,file.string()));
        size_t size=0;auto* bytes=mz_zip_reader_extract_file_to_heap(&reader.zip,"config.ini",&size,0);
        REQUIRE(bytes!=nullptr);const std::string data(static_cast<const char*>(bytes),size);mz_free(bytes);
        return data;
    };
    const auto fast=process();REQUIRE(fast.layers.size()>=5);REQUIRE(fast.fast_layers==fast.layers.size());
    CHECK(saved_profile().find("expUserProfile = 0\n")!=std::string::npos);
    auto capture_sections=[&](){
        std::vector<ExPolygons> sections;
        for(const auto& record:print.objects().front()->get_slice_index()){
            if(record.get_slice_idx(soModel)==size_t(-1))continue;
            REQUIRE(record.get_slice_idx(soModel)==sections.size());
            sections.push_back(record.get_slice(soModel));
        }
        return sections;
    };
    const auto original_slices=capture_sections();
    const auto stamp=print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp;
    config.set_key_value("material_print_speed",new ConfigOptionEnum<SLAMaterialSpeed>(slamsSlow));
    const auto slow=process();REQUIRE(slow.layers.size()==fast.layers.size());
    CHECK(saved_profile().find("expUserProfile = 1\n")!=std::string::npos);
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    config.set_key_value("material_print_speed",new ConfigOptionEnum<SLAMaterialSpeed>(slamsHighViscosity));
    const auto high=process();REQUIRE(high.layers.size()==fast.layers.size());
    CHECK(saved_profile().find("expUserProfile = 2\n")!=std::string::npos);
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    for(size_t i=0;i<fast.layers.size();++i){
        CHECK(slow.layers[i].cycle_seconds-fast.layers[i].cycle_seconds==Catch::Approx(6.));
        CHECK(high.layers[i].cycle_seconds-fast.layers[i].cycle_seconds==Catch::Approx(10.5));
        CHECK(high.layers[i].area_mm2==Catch::Approx(fast.layers[i].area_mm2));
        CHECK(high.layers[i].thickness_mm==Catch::Approx(fast.layers[i].thickness_mm));
    }
    CHECK(high.estimated_seconds-fast.estimated_seconds==Catch::Approx(10.5*fast.layers.size()));
    CHECK(high.fast_layers==fast.fast_layers);CHECK(high.slow_layers==fast.slow_layers);
    config.set_key_value("high_viscosity_tilt_time",new ConfigOptionFloat(12.));
    const auto calibrated=process();REQUIRE(calibrated.layers.size()==high.layers.size());
    for(size_t i=0;i<high.layers.size();++i)CHECK(calibrated.layers[i].cycle_seconds-high.layers[i].cycle_seconds==Catch::Approx(3.));
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    const auto final_slices=capture_sections();REQUIRE(final_slices.size()==original_slices.size());
    for(size_t i=0;i<original_slices.size();++i){
        CHECK(diff_ex(final_slices[i],original_slices[i]).empty());CHECK(diff_ex(original_slices[i],final_slices[i]).empty());
    }
    CHECK(config.option<ConfigOptionEnum<SLAMaterialSpeed>>("material_print_speed")->serialize()=="high_viscosity");
    const auto& keys=Preset::sla_printer_options();CHECK(std::find(keys.begin(),keys.end(),"high_viscosity_tilt_time")!=keys.end());
    ScopedSlic3rTemporaryDir temp("entropy_sla_cycle_legacy");
    const auto legacy=(temp.path()/"resin-cycles.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model restored;DynamicPrintConfig restored_config;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),restored_config,ctxt,&restored,false));
    REQUIRE(restored_config.option<ConfigOptionEnum<SLAMaterialSpeed>>("material_print_speed"));
    CHECK(restored_config.option<ConfigOptionEnum<SLAMaterialSpeed>>("material_print_speed")->value==slamsHighViscosity);
    REQUIRE(restored_config.option<ConfigOptionFloat>("high_viscosity_tilt_time"));
    CHECK(restored_config.option<ConfigOptionFloat>("high_viscosity_tilt_time")->value==Catch::Approx(12.));
}

TEST_CASE("Native SL1 SVG exposure archive preserves real contour holes orientation grid and completed layer ordering", "[Model][SLA]")
{
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=10.;options.display_height.value=8.;
    options.display_orientation.value=sladoLandscape;options.display_mirror_x.value=false;options.display_mirror_y.value=false;
    options.sla_archive_format.value="SL1SVG";options.sla_output_precision.value=.1;
    const Point origin(scaled(20.),scaled(30.));
    auto rect=[&](double x,double y,double w,double h){
        return Polygon(Points{Point(scaled(x)+origin.x(),scaled(y)+origin.y()),Point(scaled(x+w)+origin.x(),scaled(y)+origin.y()),
                              Point(scaled(x+w)+origin.x(),scaled(y+h)+origin.y()),Point(scaled(x)+origin.x(),scaled(y+h)+origin.y())});
    };
    ExPolygon ring(rect(1,1,5,5));auto cut=rect(2,2,2,2);cut.make_clockwise();ring.holes.push_back(cut);
    const ExPolygons shape{ring,ExPolygon(rect(7,1,2,2))};
    const auto svg=sla_svg_exposure_layer(shape,origin,options);
    CHECK(svg.find("width=\"10mm\" height=\"8mm\"")!=std::string::npos);
    CHECK(svg.find("viewBox=\"0 0 100 80\"")!=std::string::npos);
    CHECK(svg.find("10 70")!=std::string::npos);CHECK(svg.find("60 20")!=std::string::npos);
    CHECK(svg.find("20 60")!=std::string::npos);CHECK(svg.find("40 40")!=std::string::npos);
    const auto paths=[](const std::string& text,const std::string& token){
        size_t count=0,pos=0;while((pos=text.find(token,pos))!=std::string::npos){++count;pos+=token.size();}return count;
    };
    CHECK(paths(svg,"<path d=")==2);CHECK(paths(svg," Z ")==3);
    CHECK(svg.find("fill-rule: nonzero")!=std::string::npos);
    options.display_orientation.value=sladoPortrait;
    const auto portrait=sla_svg_exposure_layer(shape,origin,options);
    CHECK(portrait.find("viewBox=\"0 0 80 100\"")!=std::string::npos);CHECK(paths(portrait," Z ")==3);
    options.display_orientation.value=sladoLandscape;options.display_mirror_x.value=true;
    const auto mirrored=sla_svg_exposure_layer(shape,origin,options);
    CHECK(mirrored.find("90 70")!=std::string::npos);
    options.display_mirror_x.value=false;options.sla_output_precision.value=.05;
    const auto fine=sla_svg_exposure_layer(shape,origin,options);CHECK(fine.find("viewBox=\"0 0 200 160\"")!=std::string::npos);
    CHECK_THROWS_AS(sla_svg_exposure_layer(ExPolygons{ExPolygon(rect(-1,1,2,2))},origin,options),SlicingError);
    options.sla_output_precision.value=1.;
    CHECK_THROWS_AS(sla_svg_exposure_layer(ExPolygons{ExPolygon(rect(1,1,.05,.05))},origin,options),SlicingError);
    options.sla_output_precision.value=0.;
    CHECK_THROWS_AS(sla_svg_exposure_layer(shape,origin,options),SlicingError);

    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(10.,10.,4.),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    object->config.set_key_value("supports_enable",new ConfigOptionBool(false));
    object->config.set_key_value("pad_enable",new ConfigOptionBool(false));
    object->config.set_key_value("hollowing_enable",new ConfigOptionBool(false));
    options.display_width.value=120.;options.display_height.value=80.;
    options.display_pixels_x.value=240;options.display_pixels_y.value=160;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    options.sla_output_precision.value=.01;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto config=DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options));
    config.set_key_value("sla_archive_format",new ConfigOptionString("SL1SVG"));config.set_key_value("sla_output_precision",new ConfigOptionFloat(.01));
    print.apply(model,config);print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());REQUIRE(print.print_layers().size()>=5);
    CHECK(std::filesystem::path(print.output_filename("vector_test")).extension()==".sl1_svg");
    CHECK(std::filesystem::path(print.output_filename("vector_test")).filename()=="vector_test.sl1_svg");
    // The shared FDM-only default must no longer prevent SVG or normal
    // SLA export. A real explicit SLA template still gets evaluated.
    auto named_config=config;
    named_config.set_key_value("filename_format",new ConfigOptionString("{input_filename_base}_custom"));
    print.apply(model,named_config);
    CHECK(std::filesystem::path(print.output_filename("vector_test")).filename()=="vector_test_custom.sl1_svg");
    print.apply(model,config);REQUIRE(print.exposure_stack_ready());
    ScopedTemporaryFile file(".sl1_svg");
    {Zipper zip(file.string(),Zipper::TIGHT_COMPRESSION);REQUIRE_NOTHROW(archive.export_svg_print(zip,print,"vector_test"));zip.finalize();}
    struct Reader{mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    REQUIRE(open_zip_reader(&reader.zip,file.string()));REQUIRE(mz_zip_reader_get_num_files(&reader.zip)==print.print_layers().size()+2);
    auto read=[&](const std::string& name){
        size_t size=0;auto* bytes=mz_zip_reader_extract_file_to_heap(&reader.zip,name.c_str(),&size,0);
        REQUIRE(bytes!=nullptr);const std::string result(static_cast<const char*>(bytes),size);mz_free(bytes);return result;
    };
    CHECK(read("config.ini").find("layerHeight = ")!=std::string::npos);
    const auto profile=read("prusaslicer.ini");
    CHECK(profile.find("sla_archive_format = SL1SVG")!=std::string::npos);CHECK(profile.find("sla_output_precision = 0.01")!=std::string::npos);
    for(size_t i=0;i<print.print_layers().size();++i){
        char name[64];std::snprintf(name,sizeof(name),"vector_test%05u.svg",unsigned(i));
        CHECK(read(name)==sla_svg_exposure_layer(print.print_layers()[i].transformed_slices(),print.plate_origin(),print.printer_config()));
    }
    CHECK(print.exposure_layer(0).size()>0);
    const auto decoded=read_sl1_svg_archive(file.string());
    CHECK_FALSE(decoded.canceled);REQUIRE(decoded.layers.size()==print.print_layers().size());
    CHECK(decoded.layer_height==Catch::Approx(.5));
    for(size_t i=0;i<decoded.layers.size();++i){
        auto original=print.print_layers()[i].transformed_slices();
        for(auto& p:original)p.translate(-print.plate_origin());
        double source_area=0.,decoded_area=0.,difference=0.;
        for(const auto& p:original)source_area+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        for(const auto& p:decoded.layers[i])decoded_area+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        for(const auto& p:diff_ex(original,decoded.layers[i]))difference+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        for(const auto& p:diff_ex(decoded.layers[i],original))difference+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        CHECK(decoded_area==Catch::Approx(source_area).margin(.5));CHECK(difference<.5);
    }
    DynamicPrintConfig restored_profile;indexed_triangle_set restored_mesh;
    REQUIRE_NOTHROW(import_sla_archive(file.string(),Vec2i32(2,2),restored_mesh,restored_profile));
    REQUIRE_FALSE(restored_mesh.indices.empty());CHECK(its_num_open_edges(restored_mesh)==0);
    bool canceled=false;
    const auto discarded=read_sl1_svg_archive(file.string(),[&](int){canceled=true;return false;});
    CHECK(canceled);CHECK(discarded.canceled);CHECK(discarded.layers.empty());
    ScopedSlic3rTemporaryDir temp("entropy_sla_svg_project");
    const auto legacy=(temp.path()/"svg-format.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model restored;DynamicPrintConfig loaded;ConfigSubstitutionContext ctxt{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),loaded,ctxt,&restored,false));
    REQUIRE(loaded.option<ConfigOptionString>("sla_archive_format"));
    CHECK(loaded.option<ConfigOptionString>("sla_archive_format")->value=="SL1SVG");
    REQUIRE(loaded.option<ConfigOptionFloat>("sla_output_precision"));
    CHECK(loaded.option<ConfigOptionFloat>("sla_output_precision")->value==Catch::Approx(.01));
}

TEST_CASE("Official relative-path SL1 SVG fixture is read without external content and rejects unknown markup", "[Model][SLA]")
{
    ScopedSlic3rTemporaryDir temp("entropy_sla_svg_reader");
    const std::string profile=
        "printer_technology = SLA\nsla_archive_format = SL1SVG\nsla_output_precision = 0.1\n"
        "display_width = 10\ndisplay_height = 8\ndisplay_pixels_x = 200\ndisplay_pixels_y = 160\n"
        "display_mirror_x = 0\ndisplay_mirror_y = 0\ndisplay_orientation = landscape\n"
        "layer_height = 0.2\ninitial_layer_height = 0.3\n";
    const std::string header=
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
        "<!DOCTYPE svg PUBLIC \"-//W3C//DTD SVG 1.0//EN\" \"http://www.w3.org/TR/2001/REC-SVG-20010904/DTD/svg10.dtd\">\n"
        "<svg height=\"8mm\" width=\"10mm\" viewBox=\"0 0 100 80\" style=\"fill: white; stroke: none; fill-rule: nonzero\" "
        "xmlns=\"http://www.w3.org/2000/svg\" xmlns:svg=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\">\n";
    // Outer and hole in separate paths as emitted by the official upstream
    // historical writer. The nonzero winding rule retains the real hole.
    const auto polygon=header+"<path d=\"M 10 10 l  50 0 0 50 -50 0 z\" />\n<path d=\"M 20 20 l  0 20 20 0 0 -20 z\" />\n</svg>\n";
    auto make=[&](const std::string& path,const std::string& svg,const std::string& number){
        Zipper zip(path,Zipper::NO_COMPRESSION);
        zip.add_entry("config.ini");zip<<"jobDir = original\nnumSlow = 1\nnumFast = 0\n";
        zip.add_entry("prusaslicer.ini");zip<<profile;
        zip.add_entry("original"+number+".svg",svg.data(),svg.size());zip.finalize();
    };
    const auto valid=(temp.path()/"original.sl1_svg").string();make(valid,polygon,"00000");
    const auto stack=read_sl1_svg_archive(valid);REQUIRE(stack.layers.size()==1);REQUIRE(stack.layers.front().size()==1);
    const auto& region=stack.layers.front().front();REQUIRE(region.holes.size()==1);
    CHECK(region.area()*SCALING_FACTOR*SCALING_FACTOR==Catch::Approx(21.));
    const auto bounds=region.contour.bounding_box();
    CHECK(unscaled<double>(bounds.min.x())==Catch::Approx(1.));CHECK(unscaled<double>(bounds.max.x())==Catch::Approx(6.));
    CHECK(unscaled<double>(bounds.min.y())==Catch::Approx(2.));CHECK(unscaled<double>(bounds.max.y())==Catch::Approx(7.));
    const auto invalid=(temp.path()/"external.sl1_svg").string();make(invalid,header+"<image href=\"https://example.invalid/pixel.png\"/></svg>","00000");
    CHECK_THROWS_AS(read_sl1_svg_archive(invalid),FileIOError);
    const auto gap=(temp.path()/"gap.sl1_svg").string();make(gap,polygon,"00001");
    CHECK_THROWS_AS(read_sl1_svg_archive(gap),FileIOError);
    const auto zip_alias=(temp.path()/"official.zip").string();make(zip_alias,polygon,"00000");
    DynamicPrintConfig config;indexed_triangle_set mesh;REQUIRE_NOTHROW(import_sla_archive(zip_alias,Vec2i32(2,2),mesh,config));
    REQUIRE_FALSE(mesh.indices.empty());CHECK(its_num_open_edges(mesh)==0);
}

TEST_CASE("Official Prusa dual timing profiles estimate actual SLA layers without changing exposure geometry", "[Model][SLA]")
{
    DynamicPrintConfig official_fields;
    official_fields.set_key_value("printer_model",new ConfigOptionString("SL1S"));
    for(const char* key:sla::official_timing_keys){
        const auto* def=print_config_def.get(key);REQUIRE(def);REQUIRE(def->default_value);
        official_fields.set_key_value(key,def->default_value->clone());
        const auto& material_keys=Preset::sla_material_options();
        CHECK(std::find(material_keys.begin(),material_keys.end(),key)!=material_keys.end());
    }
    // Known official profile example: no tilt, exact published tower step
    // profile, two explicit offline wait times. Fast and slow fields differ.
    official_fields.set_key_value("use_tilt",new ConfigOptionBools({false,false}));
    official_fields.set_key_value("delay_before_exposure",new ConfigOptionFloats({3.,5.}));
    official_fields.set_key_value("delay_after_exposure",new ConfigOptionFloats({.2,.2}));
    auto official=sla::official_sla_cycle_profile(official_fields);REQUIRE(official);CHECK_FALSE(official->slx);CHECK_FALSE(official->dynamic);
    CHECK(sla::official_sla_mechanical_seconds(*official,true,.5)==Catch::Approx(3.465).margin(.005));
    CHECK(sla::official_sla_mechanical_seconds(*official,false,.5)==Catch::Approx(5.465).margin(.005));
    auto with_tilt=official_fields;with_tilt.set_key_value("use_tilt",new ConfigOptionBools({true,true}));
    with_tilt.set_key_value("tilt_down_offset_steps",new ConfigOptionInts({0,0}));
    with_tilt.set_key_value("tilt_up_offset_steps",new ConfigOptionInts({0,0}));
    const auto tilt_profile=sla::official_sla_cycle_profile(with_tilt);REQUIRE(tilt_profile);
    CHECK(sla::official_sla_mechanical_seconds(*tilt_profile,true,.5)==Catch::Approx(7.183).margin(.005));
    auto slx_fields=official_fields;slx_fields.set_key_value("printer_model",new ConfigOptionString("SLX"));
    slx_fields.set_key_value("delay_to_reflood",new ConfigOptionFloats({.4,.4}));
    const auto slx=sla::official_sla_cycle_profile(slx_fields);REQUIRE(slx);CHECK(slx->slx);
    CHECK(sla::official_sla_mechanical_seconds(*slx,true,.5)==Catch::Approx(3.667).margin(.005));
    // Generic machine must never consume the Prusa constants.
    auto generic=official_fields;generic.set_key_value("printer_model",new ConfigOptionString("Generic LCD"));
    CHECK_FALSE(sla::official_sla_cycle_profile(generic));
    auto invalid=official_fields;invalid.set_key_value("use_tilt",new ConfigOptionBools({true,true}));
    invalid.set_key_value("tilt_down_cycles",new ConfigOptionInts({0,1}));
    CHECK_THROWS_AS(sla::official_sla_cycle_profile(invalid),SlicingError);
    auto dynamic=official_fields;
    auto* dyn=dynamic.option<ConfigOptionEnumsGeneric>("dynamic_delay_before_profile");
    REQUIRE(dyn);dyn->values={1,0};
    const auto d=sla::official_sla_cycle_profile(dynamic);REQUIRE(d);CHECK(d->dynamic);
    CHECK(sla::official_sla_mechanical_seconds(*d,true,.5)==Catch::Approx(sla::official_sla_mechanical_seconds(*official,true,.5)));

    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(10.,10.,6.),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(30.,30.,0.));
    for(const char* key:{"supports_enable","pad_enable","hollowing_enable"})object->config.set_key_value(key,new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=120.;options.display_height.value=80.;options.display_pixels_x.value=240;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    options.faded_layers.value=4;options.area_fill.value=50.;options.initial_exposure_time.value=20.;options.exposure_time.value=4.;
    auto config=DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options));
    for(const auto& key:official_fields.keys())config.set_key_value(key,official_fields.option(key)->clone());
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto process=[&]{
        print.apply(model,config);print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
        REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==1);
        return print.print_report();
    };
    const auto before=process();REQUIRE(before.layers.size()>7);
    REQUIRE(before.fast_layers>0);REQUIRE(before.slow_layers==7);
    CHECK(sla::official_timing_model(print.full_print_config())=="SL1S");
    const auto stamp=print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp;
    std::vector<std::vector<uint8_t>> exposures;
    for(size_t i=0;i<before.layers.size();++i){
        const auto bytes=print.exposure_layer(i);
        const auto* data=static_cast<const uint8_t*>(bytes.data());REQUIRE(data);REQUIRE(bytes.size()>0);
        exposures.emplace_back(data,data+bytes.size());
        const double exposure=i<3?20.:std::max(4.,20.-double(i-2)*16./5.);
        CHECK(before.layers[i].cycle_seconds==Catch::Approx(exposure+sla::official_sla_mechanical_seconds(*official,i>=7,before.layers[i].thickness_mm)).margin(1.e-6));
    }
    config.set_key_value("delay_before_exposure",new ConfigOptionFloats({5.,5.}));
    const auto after=process();REQUIRE(after.layers.size()==before.layers.size());
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    for(size_t i=0;i<before.layers.size();++i){
        CHECK(after.layers[i].cycle_seconds-before.layers[i].cycle_seconds==Catch::Approx(i>=7?2.:0.).margin(1.e-6));
        const auto bytes=print.exposure_layer(i);REQUIRE(bytes.size()==exposures[i].size());
        CHECK(std::equal(exposures[i].begin(),exposures[i].end(),static_cast<const uint8_t*>(bytes.data())));
    }
    ScopedSlic3rTemporaryDir temp("entropy_sla_official_profile");
    model.set_backup_path((temp.path()/"backup").string());
    const auto legacy=(temp.path()/"official.3mf").string();REQUIRE(store_3mf(legacy.c_str(),&model,&config,false));
    Model restored;DynamicPrintConfig loaded;ConfigSubstitutionContext ctx{ForwardCompatibilitySubstitutionRule::Enable};
    REQUIRE(load_3mf(legacy.c_str(),loaded,ctx,&restored,false));
    CHECK(sla::official_timing_model(loaded)=="SL1S");
    for(const char* key:sla::official_timing_keys){REQUIRE(loaded.option(key));CHECK(loaded.option(key)->serialize()==config.option(key)->serialize());}
    REQUIRE(sla::official_sla_cycle_profile(loaded));
    // Native project settings JSON must preserve the same official profile.
    DynamicPrintConfig native_cfg=DynamicPrintConfig::full_print_config();
    native_cfg.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    native_cfg.set_key_value("printer_model",new ConfigOptionString("SL1S"));
    for(const char* key:sla::official_timing_keys)native_cfg.set_key_value(key,config.option(key)->clone());
    const auto native=(temp.path()/"official-native.3mf").string();StoreParams sp;
    sp.path=native.c_str();sp.model=&model;sp.config=&native_cfg;sp.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;REQUIRE(store_bbs_3mf(sp));
    Model native_restored;native_restored.set_backup_path((temp.path()/"native-backup").string());DynamicPrintConfig nc_loaded;
    ConfigSubstitutionContext nc{ForwardCompatibilitySubstitutionRule::Enable};PlateDataPtrs plates;std::vector<Preset*> presets;
    ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* p:presets)delete p;});
    bool bbl=false,orca=false;Semver version;REQUIRE(load_bbs_3mf(native.c_str(),&nc_loaded,&nc,&native_restored,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(sla::official_sla_cycle_profile(nc_loaded));
    for(const char* key:sla::official_timing_keys){REQUIRE(nc_loaded.option(key));CHECK(nc_loaded.option(key)->serialize()==config.option(key)->serialize());}
    const auto archive_file=(temp.path()/"official.sl1").string();REQUIRE_NOTHROW(archive.export_print(archive_file,print,"official_time"));
    struct Reader{mz_zip_archive zip{};~Reader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    REQUIRE(open_zip_reader(&reader.zip,archive_file));size_t size=0;
    auto* bytes=mz_zip_reader_extract_file_to_heap(&reader.zip,"prusaslicer.ini",&size,0);REQUIRE(bytes!=nullptr);
    const std::string ini(static_cast<const char*>(bytes),size);mz_free(bytes);
    for(const char* key:sla::official_timing_keys)CHECK(ini.find(std::string(key)+" = ")!=std::string::npos);
    config.set_key_value("printer_model",new ConfigOptionString("Generic LCD"));
    const auto generic_report=process();REQUIRE(generic_report.layers.size()==after.layers.size());
    CHECK_FALSE(sla::official_sla_cycle_profile(print.full_print_config()));
    const auto generic_file=(temp.path()/"generic.sl1").string();REQUIRE_NOTHROW(archive.export_print(generic_file,print,"generic_time"));
    Reader generic_reader;REQUIRE(open_zip_reader(&generic_reader.zip,generic_file));size=0;
    bytes=mz_zip_reader_extract_file_to_heap(&generic_reader.zip,"prusaslicer.ini",&size,0);REQUIRE(bytes!=nullptr);
    const std::string generic_ini(static_cast<const char*>(bytes),size);mz_free(bytes);
    for(const char* key:sla::official_timing_keys)CHECK(generic_ini.find(std::string(key)+" = ")==std::string::npos);
}

TEST_CASE("Variable SLA common physical layer schedule follows actual plate triangle inclination and exact manual boundaries", "[Model][SLA]")
{
    // Distinct real flat caps at different heights; both use one physical bed.
    Model model;
    auto* a=model.add_object();a->add_volume(make_cube(10.,10.,6.013),ModelVolumeType::MODEL_PART,false);
    a->add_instance()->set_offset(Vec3d(25.,25.,0.));
    auto* b=model.add_object();b->add_volume(make_cube(8.,8.,3.4),ModelVolumeType::MODEL_PART,false);
    b->add_instance()->set_offset(Vec3d(65.,25.,0.));
    for(auto* object:model.objects)
        for(const char* key:{"supports_enable","pad_enable","hollowing_enable"})object->config.set_key_value(key,new ConfigOptionBool(false));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.display_width.value=120.;options.display_height.value=80.;
    options.display_pixels_x.value=240;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.layer_height.value=.1;options.initial_layer_height.value=.1;
    auto cfg=DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options));
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    sla::VariableSLAOptions adaptive;
    CHECK_THROWS_AS(print.variable_sla_plan(adaptive),SlicingError);
    print.apply(model,cfg);print.set_task(PrintBase::TaskParams{});print.process();print.finalize();
    REQUIRE(print.exposure_stack_ready());REQUIRE(print.objects().size()==2);
    const auto stamp=print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp;
    const auto fixed=print.print_report();
    adaptive.quality=1.;adaptive.first_mm=.03;adaptive.base_mm=.05;
    adaptive.zones={{2.,2.35,.03}};
    const auto plan=print.variable_sla_plan(adaptive);
    REQUIRE(plan.layers.size()>30);CHECK(plan.total_height_mm==Catch::Approx(6.013).margin(.001));
    CHECK(plan.layers.front().height_mm==Catch::Approx(.03));CHECK(plan.layers[1].height_mm==Catch::Approx(.05));
    CHECK(plan.layers[2].height_mm==Catch::Approx(.05));CHECK(plan.layers[2].adhesion);
    bool reached_manual_begin=false,reached_manual_end=false,coarse=false,cap_refined=false;
    double previous=0.,sum=0.;
    for(const auto& layer:plan.layers) {
        CHECK(layer.bottom_mm==Catch::Approx(previous).margin(1e-9));
        CHECK(layer.top_mm>layer.bottom_mm);CHECK(layer.height_mm==Catch::Approx(layer.top_mm-layer.bottom_mm).margin(1e-9));
        CHECK(layer.sample_mm==Catch::Approx((layer.bottom_mm+layer.top_mm)*.5).margin(1e-9));
        CHECK(layer.height_mm<=.150001);
        if(std::abs(layer.bottom_mm-2.)<1e-9)reached_manual_begin=true;
        if(std::abs(layer.top_mm-2.35)<1e-9)reached_manual_end=true;
        if(layer.bottom_mm>=2.-1e-9&&layer.top_mm<=2.35+1e-9){CHECK(layer.manual);CHECK(layer.height_mm<=.030001);}
        if(layer.bottom_mm>1.&&layer.top_mm<1.8&&layer.height_mm>.09)coarse=true;
        if(layer.bottom_mm<3.4&&layer.top_mm>=3.4&&layer.height_mm<=.030001)cap_refined=true;
        sum+=layer.height_mm;previous=layer.top_mm;
    }
    CHECK(reached_manual_begin);CHECK(reached_manual_end);CHECK(coarse);CHECK(cap_refined);
    CHECK(sum==Catch::Approx(plan.total_height_mm).margin(1e-9));
    CHECK(previous==Catch::Approx(plan.total_height_mm).margin(1e-9));
    const auto variable_geometry=print.variable_sla_sections(adaptive);
    REQUIRE(variable_geometry.sections.size()==plan.layers.size());
    bool below_both=false,only_tall=false;
    for(size_t i=0;i<variable_geometry.sections.size();++i) {
        const auto z=variable_geometry.schedule.layers[i].sample_mm;
        const auto& row=variable_geometry.sections[i];
        if(z>1.&&z<3.3){CHECK(row.model_area_mm2==Catch::Approx(164.).margin(.01));below_both=true;}
        if(z>3.5&&z<5.8){CHECK(row.model_area_mm2==Catch::Approx(100.).margin(.01));only_tall=true;}
    }
    CHECK(below_both);CHECK(only_tall);
    CHECK(variable_geometry.model_volume_mm3==Catch::Approx(818.9).margin(5.));
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    CHECK(print.print_report().layers.size()==fixed.layers.size());
    // Shared exact raft boundary and final partial thickness, no dropped slab.
    auto basic=adaptive;basic.zones.clear();
    const auto boundaries=sla::plan_variable_sla(.817,{{0.,.817,0.}},basic,{.263,.527});
    REQUIRE_FALSE(boundaries.layers.empty());CHECK(boundaries.layers.back().top_mm==Catch::Approx(.817));
    for(const double z:{.263,.527})
        CHECK(std::any_of(boundaries.layers.begin(),boundaries.layers.end(),[z](const auto& l){return std::abs(l.top_mm-z)<1e-9;}));
    auto invalid=adaptive;invalid.zones.push_back({2.2,2.6,.05});
    CHECK_THROWS_AS(print.variable_sla_plan(invalid),SlicingError);
    invalid=adaptive;invalid.zones={{0.,.5,.03}};CHECK_THROWS_AS(print.variable_sla_plan(invalid),SlicingError);
    invalid=adaptive;invalid.min_mm=.027;CHECK_THROWS_AS(print.variable_sla_plan(invalid),SlicingError);
    // Explicit capacity guard; never silently downsample this input.
    indexed_triangle_set oversized;oversized.indices.resize(1000001);
    std::vector<sla::VariableSLAFacet> facets;double top=0.;
    CHECK_THROWS_AS(sla::add_variable_sla_facets(facets,oversized,0.,10.,top),SlicingError);
    CHECK(facets.empty());CHECK(top==0.);CHECK(print.print_report().layers.size()==fixed.layers.size());
}

TEST_CASE("Variable SLA geometry slices actual shells, cavity and drain, plus native support and pad on one grid", "[Model][SLA]")
{
    Model model;auto* object=model.add_object();
    object->add_volume(make_cube(20.,20.,20.),ModelVolumeType::MODEL_PART,false);
    object->add_instance()->set_offset(Vec3d(35.,35.,0.));
    SLAFullPrintConfig options;options.printer_technology.value=ptSLA;
    options.supports_enable.value=false;options.pad_enable.value=false;options.hollowing_enable.value=false;
    options.layer_height.value=.5;options.initial_layer_height.value=.5;
    options.display_width.value=100.;options.display_height.value=80.;
    options.display_pixels_x.value=200;options.display_pixels_y.value=160;
    options.display_orientation.value=sladoLandscape;options.absolute_correction.value=0.;options.elefant_foot_compensation.value=0.;
    SL1Archive archive;SLAPrint print;print.set_printer(&archive);
    auto run=[&]{
        print.apply(model,DynamicPrintConfig(static_cast<const SLAPrinterConfig&>(options)));
        print.set_task(PrintBase::TaskParams{});print.process();print.finalize();REQUIRE(print.exposure_stack_ready());
    };
    sla::VariableSLAOptions variable;variable.zones={{4.,4.35,.03}};variable.quality=.8;
    CHECK_THROWS_AS(print.variable_sla_sections(variable),SlicingError);
    run();
    const auto stamp=print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp;
    const auto fixed=print.print_report();
    const auto immutable=print.capture_variable_sla_geometry();
    const auto solid=print.variable_sla_sections(variable);
    std::vector<sla::VariableSLAProgressPhase> phases;
    sla::VariableSLAAnalysisControl control;control.progress=[&](auto phase,size_t done,size_t total){CHECK(done<=total);phases.push_back(phase);};
    const auto background=sla::variable_sla_sections_from_snapshot(immutable,variable,control);
    CHECK(background.csv()==solid.csv());REQUIRE_FALSE(phases.empty());CHECK(phases.front()==sla::VariableSLAProgressPhase::Planning);CHECK(phases.back()==sla::VariableSLAProgressPhase::Finished);
    CHECK(std::find(phases.begin(),phases.end(),sla::VariableSLAProgressPhase::Objects)!=phases.end());
    CHECK(std::find(phases.begin(),phases.end(),sla::VariableSLAProgressPhase::Merge)!=phases.end());
    std::atomic<bool> stop{false};sla::VariableSLAAnalysisControl cancel;
    cancel.cancel=[&]{if(stop.load())throw SlicingError("synthetic canceled variable analysis");};
    cancel.progress=[&](auto phase,size_t done,size_t){if(phase==sla::VariableSLAProgressPhase::Merge&&done>=1)stop.store(true);};
    CHECK_THROWS_AS(sla::variable_sla_sections_from_snapshot(immutable,variable,cancel),SlicingError);
    CHECK(stop.load());CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);

    REQUIRE(solid.sections.size()==solid.schedule.layers.size());CHECK(solid.sections.size()>fixed.layers.size());
    CHECK(solid.model_volume_mm3==Catch::Approx(8000.).margin(2.));CHECK(solid.merged_volume_mm3==Catch::Approx(solid.model_volume_mm3));
    CHECK(solid.support_volume_mm3==0.);CHECK(solid.pad_volume_mm3==0.);
    const auto csv=solid.csv();CHECK(csv.find("planning_only")!=std::string::npos);CHECK(size_t(std::count(csv.begin(),csv.end(),'\n'))==solid.sections.size()+1);
    for(const auto& row:solid.sections)CHECK(row.model_area_mm2==Catch::Approx(400.).margin(.01));
    CHECK(print.objects().front()->step_state_with_timestamp(slaposObjectSlice).timestamp==stamp);
    CHECK(print.print_report().layers.size()==fixed.layers.size());
    options.hollowing_enable.value=true;options.hollowing_min_thickness.value=2.;
    run();
    REQUIRE_FALSE(print.objects().front()->hollowed_interior_mesh().indices.empty());
    const auto hollow=print.variable_sla_sections(variable);
    CHECK(sla::variable_sla_sections_from_snapshot(immutable,variable).csv()==solid.csv()); // immutable pre-edit physical geometry
    CHECK(hollow.model_volume_mm3<solid.model_volume_mm3);CHECK(hollow.model_volume_mm3>0.);
    object->sla_drain_holes.emplace_back(Vec3f(10.f,10.f,0.f),Vec3f(0.f,0.f,1.f),2.f,8.f);
    run();
    const auto drilled=print.variable_sla_sections(variable);
    CHECK(drilled.model_volume_mm3<hollow.model_volume_mm3-1.);
    bool bottom_open=false;
    for(size_t i=0;i<drilled.sections.size();++i)
        if(drilled.schedule.layers[i].sample_mm<1.&&drilled.sections[i].model_area_mm2<395.)bottom_open=true;
    CHECK(bottom_open);
    // Same actual native support and pad production pipeline, independent
    // geometry sections sampled on the single variable height grid.
    object->sla_drain_holes.clear();options.hollowing_enable.value=false;
    options.supports_enable.value=true;options.support_object_elevation.value=5.;
    options.support_points_density_relative.value=100;options.pad_enable.value=true;options.pad_around_object.value=false;
    run();
    REQUIRE_FALSE(print.objects().front()->support_mesh().empty());REQUIRE_FALSE(print.objects().front()->pad_mesh().empty());
    auto support_options=variable;support_options.zones.clear();
    const auto supported=print.variable_sla_sections(support_options);
    REQUIRE(supported.sections.size()==supported.schedule.layers.size());
    CHECK(supported.model_volume_mm3==Catch::Approx(8000.).margin(35.));
    CHECK(supported.support_volume_mm3>0.);CHECK(supported.pad_volume_mm3>0.);
    CHECK(supported.merged_volume_mm3<=supported.model_volume_mm3+supported.support_volume_mm3+supported.pad_volume_mm3+1e-6);
    CHECK(supported.merged_volume_mm3>supported.model_volume_mm3);
    bool saw_pad=false,saw_support=false,saw_model=false;
    for(const auto& row:supported.sections) {
        saw_pad=saw_pad||row.pad_area_mm2>0.;saw_support=saw_support||row.support_area_mm2>0.;saw_model=saw_model||row.model_area_mm2>0.;
        CHECK(row.merged_area_mm2+1e-5>=std::max({row.model_area_mm2,row.support_area_mm2,row.pad_area_mm2}));
    }
    CHECK(saw_pad);CHECK(saw_support);CHECK(saw_model);
    sla::VariableLaserOptions vectors;
    vectors.spacing_mm=1.2;vectors.angle_degrees=30.;vectors.alternate=true;vectors.density_percent=70.;
    vectors.contour_passes=2;vectors.contour_gap_mm=.3;vectors.short_threshold_mm=20.;vectors.first_layer_passes=3;
    ScopedTemporaryFile vector_file(".zip");SLALaserVectorStackSummary summary;
    {Zipper zip(vector_file.string(),Zipper::NO_COMPRESSION);summary=sla::export_variable_laser_stack(supported,zip,vectors);
     REQUIRE(summary.complete);zip.finalize();}
    REQUIRE(summary.layers==supported.sections.size());
    struct VariableReader{mz_zip_archive zip{};~VariableReader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    REQUIRE(open_zip_reader(&reader.zip,vector_file.string()));
    REQUIRE(mz_zip_reader_get_num_files(&reader.zip)==summary.layers+3);
    auto read=[&](const std::string& name){
        const int id=mz_zip_reader_locate_file(&reader.zip,name.c_str(),nullptr,0);REQUIRE(id>=0);
        mz_zip_archive_file_stat st{};REQUIRE(mz_zip_reader_file_stat(&reader.zip,mz_uint(id),&st));
        std::string bytes(size_t(st.m_uncomp_size),'\0');REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip,mz_uint(id),bytes.data(),bytes.size(),0));return bytes;
    };
    double contour=0.,fill=0.,weighted_fill=0.;
    for(size_t i=0;i<summary.layers;++i){
        const auto plan=sla::variable_laser_layer(supported,i,vectors);
        CHECK(plan.z_mm==Catch::Approx(supported.schedule.layers[i].sample_mm));
        CHECK(plan.area_mm2==Catch::Approx(supported.sections[i].merged_area_mm2).margin(.001));
        CHECK(plan.angle_degrees==Catch::Approx(i%2?120.:30.));CHECK(plan.geometry_passes==(i==0?3:1));
        CHECK(read(sla_laser_vector_entry_name(i))==plan.csv());
        contour+=plan.contour_length_mm;fill+=plan.hatch_length_mm;weighted_fill+=plan.weighted_fill_length_mm();
    }
    CHECK(summary.contour_length_mm==Catch::Approx(contour));CHECK(summary.hatch_length_mm==Catch::Approx(fill));CHECK(summary.weighted_fill_length_mm==Catch::Approx(weighted_fill));
    CHECK(read("layers.csv")==supported.csv());CHECK(read("manifest.csv").find("bottom_mm,top_mm,sample_mm,height_mm")!=std::string::npos);
    CHECK(read("README.txt").find("NOT A PRINTER JOB")!=std::string::npos);
    auto grid=vectors;grid.alternate=false;grid.grid=true;auto concentric=grid;concentric.grid=false;concentric.concentric=true;
    const auto chosen_size=std::find_if(supported.sections.begin(),supported.sections.end(),[](const auto& row){return row.merged_area_mm2>0.;})-supported.sections.begin();
    REQUIRE(size_t(chosen_size)<supported.sections.size());
    CHECK(sla::variable_laser_layer(supported,size_t(chosen_size),grid).grid);
    CHECK(sla::variable_laser_layer(supported,size_t(chosen_size),concentric).concentric);
    auto bad=grid;bad.alternate=true;CHECK_THROWS_AS(sla::variable_laser_layer(supported,0,bad),SlicingError);
    ScopedTemporaryFile canceled(".zip");
    {Zipper zip(canceled.string(),Zipper::NO_COMPRESSION);const auto partial=sla::export_variable_laser_stack(supported,zip,vectors,[](size_t i,size_t){return i<2;});
     CHECK_FALSE(partial.complete);CHECK(partial.layers==2);}
    const auto no_profiles=sla::inspect_variable_process(supported,vectors,{});
    REQUIRE(no_profiles.layers.size()==supported.sections.size());
    CHECK(no_profiles.missing==supported.sections.size());CHECK(no_profiles.explicit_rows==0);CHECK(no_profiles.known_scan_only_seconds==0.);
    for(const auto& row:no_profiles.layers){CHECK_FALSE(row.profile);CHECK_FALSE(row.scan_only_seconds);}
    // Synthetic numeric test metadata only, deliberately no suggested defaults.
    const auto slab=supported.schedule.layers[size_t(chosen_size)];
    sla::VariableProcessProfile supplied{slab.adhesion,slab.height_mm,2.,30.,10.,25.,8.};
    const auto reviewed=sla::inspect_variable_process(supported,vectors,{supplied});
    REQUIRE(reviewed.layers.size()==supported.sections.size());CHECK(reviewed.explicit_rows>0);CHECK(reviewed.missing>0);
    const auto& actual_row=reviewed.layers[size_t(chosen_size)];
    REQUIRE(actual_row.profile);REQUIRE(actual_row.scan_only_seconds);
    const auto vector=sla::variable_laser_layer(supported,size_t(chosen_size),vectors);
    CHECK(*actual_row.scan_only_seconds==Catch::Approx(vector.weighted_contour_length_mm()/8.+vector.weighted_fill_length_mm()/10.));
    CHECK(actual_row.profile->exposure_seconds==2.);CHECK(actual_row.profile->fill_power_percent==30.);
    supplied.fill_power_percent=0.;
    const auto zero=sla::inspect_variable_process(supported,vectors,{supplied});
    CHECK(zero.explicit_rows==0);CHECK(zero.zero_power==reviewed.explicit_rows);
    REQUIRE(zero.layers[size_t(chosen_size)].profile);CHECK(zero.layers[size_t(chosen_size)].profile->fill_power_percent==0.);
    CHECK(zero.csv().find("zero_power")!=std::string::npos);CHECK(zero.csv().find("planning_only")!=std::string::npos);
    CHECK_THROWS_AS(sla::inspect_variable_process(supported,vectors,{supplied,supplied}),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_process_profiles("N,0.05,2,30,0,25,8"),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_process_profiles("N,0.05,2,0,10,25,8\nN,0.05,2,30,10,25,8"),SlicingError);
    const auto parsed=sla::parse_variable_process_profiles("N,0.05,2,0,10,25,8");
    REQUIRE(parsed.size()==1);CHECK(parsed.front().fill_power_percent==0.);
    // Real variable stack: selected physical slab and actual sampled history.
    size_t selected=supported.sections.size()-1;
    while(selected>0&&supported.sections[selected].model_area_mm2<=0.)--selected;
    REQUIRE(selected>0);
    const auto box=sla::variable_preview_bounds(supported);CHECK(box.valid());CHECK(box.high.z()==Catch::Approx(supported.schedule.total_height_mm));
    const auto scene=sla::variable_preview_scene(supported,selected,vectors,true,20,sla::VariablePreviewColor::Thickness,{});
    REQUIRE_FALSE(scene.triangles.empty());CHECK(scene.displayed_layers.back()==selected);CHECK(scene.displayed_layers.size()==std::min(selected,size_t(20))+1);
    CHECK(scene.history_total==selected);CHECK(scene.z_mm==Catch::Approx(supported.schedule.layers[selected].top_mm));
    const auto expected_paths=sla::variable_laser_layer(supported,selected,vectors);
    CHECK(scene.paths.size()==expected_paths.contours.size()+expected_paths.hatches.size());
    CHECK(sla::variable_preview_visible_paths(scene.paths.size(),0)==0);CHECK(sla::variable_preview_visible_paths(scene.paths.size(),1000)==scene.paths.size());
    for(const auto& path:scene.paths){CHECK(path.a.z()==Catch::Approx(supported.schedule.layers[selected].sample_mm));CHECK(path.b.z()==Catch::Approx(path.a.z()));}
    double top_model_area=0.;
    for(const auto& face:scene.triangles){
        CHECK(face.layer<=selected);const auto& slab=supported.schedule.layers[face.layer];REQUIRE(face.scalar);
        CHECK(*face.scalar==Catch::Approx(slab.height_mm));
        for(const auto& v:face.points){CHECK(v.z()>=slab.bottom_mm-1e-8);CHECK(v.z()<=slab.top_mm+1e-8);}
        if(face.layer==selected&&face.role==sla::VariablePreviewRole::Model&&std::all_of(face.points.begin(),face.points.end(),[&](const auto& v){return std::abs(v.z()-slab.top_mm)<1e-8;}))
            top_model_area+=std::abs((face.points[1]-face.points[0]).cross(face.points[2]-face.points[0]).z())*.5;
    }
    CHECK(top_model_area==Catch::Approx(supported.sections[selected].model_area_mm2).margin(.001));
    const auto selected_only=sla::variable_preview_scene(supported,selected,vectors,false,20,sla::VariablePreviewColor::FillPower,{});
    CHECK(selected_only.displayed_layers.size()==1);CHECK_FALSE(selected_only.triangles.empty());
    for(const auto& face:selected_only.triangles){CHECK_FALSE(face.historical);CHECK_FALSE(face.scalar);}
    const auto selected_slab=supported.schedule.layers[selected];
    sla::VariableProcessProfile reference{selected_slab.adhesion,selected_slab.height_mm,2.,0.,10.,25.,8.};
    const auto explicit_zero=sla::variable_preview_scene(supported,selected,vectors,false,20,sla::VariablePreviewColor::FillPower,{reference});
    REQUIRE_FALSE(explicit_zero.triangles.empty());REQUIRE(explicit_zero.triangles.front().scalar);CHECK(*explicit_zero.triangles.front().scalar==0.);
    CHECK_THROWS_AS(sla::variable_preview_scene(supported,selected,vectors,false,20,sla::VariablePreviewColor::Component,{},1),SlicingError);
    // Explicit synthetic inputs only, never recommended machine settings.
    reference.fill_power_percent=30.;
    const std::string timing_text=std::string(selected_slab.adhesion?"A":"N")+",0,-,2,1,3,0,1,2,2";
    const auto timing=sla::parse_variable_auxiliary_profiles(timing_text);
    REQUIRE(timing.size()==1);CHECK(timing.front().up_distance_mm==0.);CHECK_FALSE(timing.front().up_speed_mm_s);
    const auto offline=sla::inspect_variable_offline_plan(supported,vectors,{reference},timing);
    REQUIRE(offline.rows.size()==supported.sections.size());
    CHECK(offline.complete_input_layers>0);CHECK(offline.complete_input_layers+offline.missing_input_layers==supported.sections.size());
    double expected_aux=0.;
    for(size_t i=0;i<offline.rows.size();++i){
        const auto& row=offline.rows[i];const auto& p=offline.process.layers[i];
        if(p.slab.adhesion==selected_slab.adhesion){
            const double expected=6.+(i%2==0?2.:0.);
            CHECK(row.known_auxiliary_seconds==Catch::Approx(expected));expected_aux+=expected;
            REQUIRE(row.auxiliary_seconds[0]);CHECK(*row.auxiliary_seconds[0]==0.);
            CHECK(row.missing_auxiliary==0);
            if(p.scan_only_seconds){REQUIRE(row.configured_phase_sum_seconds);CHECK(*row.configured_phase_sum_seconds==Catch::Approx(expected+*p.scan_only_seconds));}
            else CHECK_FALSE(row.configured_phase_sum_seconds);
        }else{CHECK(row.missing_auxiliary==6);CHECK_FALSE(row.configured_phase_sum_seconds);}
    }
    CHECK(offline.known_auxiliary_seconds==Catch::Approx(expected_aux));
    CHECK(offline.known_phase_seconds==Catch::Approx(expected_aux+offline.process.known_scan_only_seconds));
    const auto unknown=sla::inspect_variable_offline_plan(supported,vectors,{},{});
    CHECK(unknown.complete_input_layers==0);CHECK(unknown.missing_auxiliary_phases==6*supported.sections.size());CHECK(unknown.known_phase_seconds==0.);
    CHECK_THROWS_AS(sla::parse_variable_auxiliary_profiles(timing_text+"\n"+timing_text),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_auxiliary_profiles("N,0,-,2,1,3,0,1,2,2.5"),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_auxiliary_profiles("N,0,-,2,1,3,0,1,-2,2"),SlicingError);
    const auto bytes=sla::export_variable_offline_json(supported,vectors,{reference},timing);
    const auto json=nlohmann::json::parse(bytes);CHECK(json.at("planningOnly").get<bool>());CHECK(json.at("notPrinterJob").get<bool>());
    CHECK(json.at("geometry").at("model_volume_mm3").get<double>()==Catch::Approx(supported.model_volume_mm3));
    REQUIRE(json.at("layers").size()==supported.sections.size());
    const auto& saved=json.at("layers").at(selected);
    CHECK(saved.at("sample_z_mm").get<double>()==Catch::Approx(selected_slab.sample_mm));
    CHECK(saved.at("height_mm").get<double>()==Catch::Approx(selected_slab.height_mm));
    CHECK(saved.at("area_mm2").at("merged").get<double>()==Catch::Approx(supported.sections[selected].merged_area_mm2));
    CHECK(saved.at("auxiliary_s").at("up").get<double>()==0.);
    REQUIRE(offline.rows[selected].configured_phase_sum_seconds);
    CHECK(saved.at("configured_phase_sum_s").get<double>()==Catch::Approx(*offline.rows[selected].configured_phase_sum_seconds));
    const auto& neutral=saved.at("neutral_vectors");
    CHECK(neutral.at("contour_segments").size()==expected_paths.contours.size());CHECK(neutral.at("fill_segments").size()==expected_paths.hatches.size());
    if(!expected_paths.contours.empty()){
        const auto& v=expected_paths.contours.front();const auto& j=neutral.at("contour_segments").at(0);
        CHECK(j.at(0).get<double>()==Catch::Approx(v.start.x()));CHECK(j.at(3).get<double>()==Catch::Approx(v.end.y()));
    }
    const auto no_json=nlohmann::json::parse(sla::export_variable_offline_json(supported,vectors,{},{}));
    CHECK(no_json.at("layers").at(selected).at("auxiliary_s").at("up").is_null());
    CHECK(no_json.at("layers").at(selected).at("configured_phase_sum_s").is_null());
    CHECK_THROWS_AS(sla::export_variable_offline_json(supported,vectors,{reference},timing,[&](size_t i,size_t){return i<supported.sections.size()+1;}),SlicingError);
    REQUIRE(selected>2);
    auto over=vectors;
    const std::string ranges="1,1,-,-,-,10,-,8\n"+std::to_string(selected)+","+std::to_string(selected+1)+",4,2,0,20,25,10";
    over.overrides=sla::parse_variable_overrides(ranges);REQUIRE(over.overrides.size()==2);
    const auto r=sla::inspect_variable_process(supported,over,{});
    CHECK(r.overridden==3);CHECK(r.partial==1);CHECK(r.zero_power==2);
    CHECK(r.layers.front().status==sla::VariableProcessStatus::Partial);CHECK_FALSE(r.layers.front().profile);REQUIRE(r.layers.front().scan_only_seconds);
    REQUIRE(r.layers[selected].profile);CHECK(r.layers[selected].profile->fill_power_percent==0.);
    CHECK(r.layers[selected].override_first==selected);CHECK(r.layers[selected].override_last==selected+1);
    CHECK(r.layers[selected].geometry_passes==4);CHECK(r.layers[selected-2].geometry_passes==1);
    const auto repeated=sla::variable_laser_layer(supported,selected,over);
    CHECK(repeated.geometry_passes==4);CHECK(repeated.contour_length_mm==Catch::Approx(expected_paths.contour_length_mm));
    CHECK(repeated.hatches.size()==expected_paths.hatches.size());CHECK(repeated.weighted_fill_length_mm()==Catch::Approx(4.*repeated.hatch_length_mm));
    REQUIRE(r.layers[selected].scan_only_seconds);
    CHECK(*r.layers[selected].scan_only_seconds==Catch::Approx(repeated.weighted_contour_length_mm()/10.+repeated.weighted_fill_length_mm()/20.));
    CHECK(r.csv().find("range_first,range_last,geometry_passes")!=std::string::npos);
    const auto repeated_scene=sla::variable_preview_scene(supported,selected,over,false,20,sla::VariablePreviewColor::FillPower,{});
    CHECK(repeated_scene.paths.size()==4*(expected_paths.contours.size()+expected_paths.hatches.size()));
    REQUIRE_FALSE(repeated_scene.triangles.empty());REQUIRE(repeated_scene.triangles.front().scalar);
    CHECK(*repeated_scene.triangles.front().scalar==0.);
    const auto repeated_json=nlohmann::json::parse(sla::export_variable_offline_json(supported,over,{},{}));
    CHECK(repeated_json.at("layers").at(selected).at("neutral_vectors").at("geometry_passes")==4);
    CHECK(repeated_json.at("layers").at(selected).at("range_first")==selected);
    CHECK(repeated_json.at("layers").at(0).at("profile_status")=="partial");
    CHECK(repeated_json.at("layers").at(0).at("process_reference").at("fill_power_percent").is_null());
    CHECK(repeated_json.at("layers").at(0).at("process_reference").at("fill_speed_mm_s")==10.);
    CHECK_THROWS_AS(sla::parse_variable_overrides("1,2,2,-,-,-,-,-\n2,3,3,-,-,-,-,-"),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_overrides("1,2,0,-,-,-,-,-"),SlicingError);
    auto beyond=over;beyond.overrides.back().last=supported.sections.size()+1;
    CHECK_THROWS_AS(sla::inspect_variable_process(supported,beyond,{}),SlicingError);
    // Real angular hatch segments of different lengths, explicit short and regular process references.
    REQUIRE(expected_paths.hatches.size()>1);
    double min_length=std::numeric_limits<double>::infinity(),max_length=0.;
    for(const auto& line:expected_paths.hatches){const double n=(line.end-line.start).norm();min_length=std::min(min_length,n);max_length=std::max(max_length,n);}
    REQUIRE(max_length>min_length+1.e-6);
    auto classified=over;classified.short_threshold_mm=(min_length+max_length)*.5;
    const std::string class_text=std::string(selected_slab.adhesion?"A":"N")+",0,5,40,10";
    classified.segment_profiles=sla::parse_variable_segment_profiles(class_text);
    const auto class_plan=sla::variable_laser_layer(supported,selected,classified);
    REQUIRE(class_plan.short_fill_segments>0);REQUIRE(class_plan.short_fill_segments<class_plan.hatches.size());
    const auto class_report=sla::inspect_variable_process(supported,classified,{reference});
    const auto& class_row=class_report.layers[selected];
    CHECK(class_row.short_segments==class_plan.short_fill_segments);CHECK(class_row.regular_segments==class_plan.hatches.size()-class_plan.short_fill_segments);
    CHECK(class_row.weighted_short_mm==Catch::Approx(class_plan.weighted_short_fill_length_mm()));
    CHECK(class_row.weighted_regular_mm==Catch::Approx(class_plan.weighted_fill_length_mm()-class_plan.weighted_short_fill_length_mm()));
    REQUIRE(class_row.segment_references[0]);CHECK(*class_row.segment_references[0]==0.);
    REQUIRE(class_row.segment_references[2]);CHECK(*class_row.segment_references[2]==40.);
    REQUIRE(class_row.short_scan_seconds);REQUIRE(class_row.regular_scan_seconds);REQUIRE(class_row.scan_only_seconds);
    CHECK(*class_row.short_scan_seconds==Catch::Approx(class_row.weighted_short_mm/5.));
    CHECK(*class_row.regular_scan_seconds==Catch::Approx(class_row.weighted_regular_mm/10.));
    // The physical-range contour speed is 10; class settings only change fill references.
    CHECK(*class_row.scan_only_seconds==Catch::Approx(*class_row.short_scan_seconds+*class_row.regular_scan_seconds+class_plan.weighted_contour_length_mm()/10.));
    CHECK(class_row.reference_complete);CHECK(class_row.status==sla::VariableProcessStatus::ZeroPower);
    CHECK(class_report.csv().find("short_power,short_speed,regular_power,regular_speed")!=std::string::npos);
    const auto colored=sla::variable_preview_scene(supported,selected,classified,false,20,sla::VariablePreviewColor::FillPower,{reference});
    size_t short_paths=0,long_paths=0;
    for(const auto& p:colored.paths){
        if(p.role==sla::VariablePreviewRole::ShortFill){++short_paths;REQUIRE(p.power_reference);CHECK(*p.power_reference==0.);REQUIRE(p.speed_reference);CHECK(*p.speed_reference==5.);}
        else if(p.role==sla::VariablePreviewRole::Fill||p.role==sla::VariablePreviewRole::CrossFill){++long_paths;REQUIRE(p.power_reference);CHECK(*p.power_reference==40.);REQUIRE(p.speed_reference);CHECK(*p.speed_reference==10.);}
    }
    CHECK(short_paths==class_row.short_segments*class_plan.geometry_passes);CHECK(long_paths==class_row.regular_segments*class_plan.geometry_passes);
    const auto class_json=nlohmann::json::parse(sla::export_variable_offline_json(supported,classified,{reference},{}));
    const auto& class_json_row=class_json.at("layers").at(selected);
    CHECK(class_json_row.at("segment_reference").at("short").at("power_percent")==0.);
    CHECK(class_json_row.at("neutral_vectors").at("fill_classes").size()==class_plan.hatches.size());
    const auto partial_classes=sla::inspect_variable_process(supported,classified,{});
    CHECK(partial_classes.has_segment_profiles);
    auto disabled=classified;disabled.short_threshold_mm=0.;
    CHECK_FALSE(sla::inspect_variable_process(supported,disabled,{}).has_segment_profiles);
    CHECK_THROWS_AS(sla::parse_variable_segment_profiles("N,0,5,40,10\nN,1,5,40,10"),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_segment_profiles("N,0,0,40,10"),SlicingError);
    SLALaserVectorPlan exact_threshold;exact_threshold.short_fill_threshold_mm=2.;
    CHECK_FALSE(exact_threshold.is_short_fill(SLALaserVectorSegment{Vec2d(0.,0.),Vec2d(2.,0.)}));
    // Travel geometry is composed solely of the actual ordered path endpoint
    // gaps, including the real between-pass gap, never a guessed home move.
    auto travel_vectors=classified;travel_vectors.travel_reference=sla::parse_variable_travel_reference("20,0.1,0.02,0.03");
    const auto travel=sla::variable_neutral_travel(class_plan);
    double gap_mm=0.;size_t actual_gaps=0;
    for(size_t i=1;i<colored.paths.size();++i){
        const double d=(colored.paths[i].a-colored.paths[i-1].b).norm();
        if(d>1.e-9){gap_mm+=d;++actual_gaps;}
    }
    CHECK(travel.gaps==actual_gaps);CHECK(travel.gaps==colored.travel.size());CHECK(travel.weighted_gap_mm==Catch::Approx(gap_mm).margin(1.e-7));
    for(const auto& gap:colored.travel){
        REQUIRE(gap.after_scan>0);REQUIRE(gap.after_scan<colored.paths.size());
        CHECK((gap.a-colored.paths[gap.after_scan-1].b).norm()==Catch::Approx(0.));
        CHECK((gap.b-colored.paths[gap.after_scan].a).norm()==Catch::Approx(0.));
    }
    REQUIRE(travel.gaps>0);
    const auto tt=sla::variable_neutral_travel_timing(class_plan,travel_vectors.travel_reference);
    REQUIRE(tt.configured_sum);CHECK(tt.missing==0);
    CHECK(*tt.configured_sum==Catch::Approx(gap_mm/20.+.1*travel.gaps+.05*travel.runs));
    const auto unknown_travel=sla::variable_neutral_travel_timing(class_plan,sla::parse_variable_travel_reference("-,-,-,-"));
    CHECK(unknown_travel.missing==4);CHECK_FALSE(unknown_travel.configured_sum);
    CHECK_FALSE(sla::parse_variable_travel_reference(""));CHECK_THROWS_AS(sla::parse_variable_travel_reference("0,0,0,0"),SlicingError);
    const auto travel_report=sla::inspect_variable_offline_plan(supported,travel_vectors,{reference},timing);
    REQUIRE(travel_report.process.has_travel_reference);
    CHECK(travel_report.process.layers[selected].travel.gaps==actual_gaps);
    CHECK(travel_report.known_phase_seconds==Catch::Approx(travel_report.process.known_scan_only_seconds+travel_report.known_auxiliary_seconds+travel_report.process.known_travel_seconds));
    const auto travel_json=nlohmann::json::parse(sla::export_variable_offline_json(supported,travel_vectors,{reference},timing));
    const auto& gap_json=travel_json.at("layers").at(selected).at("non_printing_moves");
    CHECK(gap_json.at("weighted_gap_count")==actual_gaps);CHECK(gap_json.at("weighted_gap_mm").get<double>()==Catch::Approx(gap_mm));
    CHECK(gap_json.at("timing").at("configured_sum_s").get<double>()==Catch::Approx(*tt.configured_sum));
    const auto both_aux=sla::parse_variable_auxiliary_profiles("A,0,-,2,1,3,0,1,2,2\nN,0,-,2,1,3,0,1,2,2");
    const std::string mechanism_text="SCRAPER,1,2,2,3,2,1,-\nPUMP,1,2,1,1,-,-,20\nDETACH_UP,1,2,1,1,2,1,-\nCALIBRATION,2,2,1,-,2,1,-\nRESIN_TEMP,1,2,1,-,-,-,25";
    const auto mechanisms=sla::parse_variable_mechanisms(mechanism_text);REQUIRE(mechanisms.size()==5);
    const auto base_aux=sla::inspect_variable_offline_plan(supported,travel_vectors,{reference},both_aux);
    const auto mechanism_report=sla::inspect_variable_offline_plan(supported,travel_vectors,{reference},both_aux,{},mechanisms);
    REQUIRE(mechanism_report.rows.size()>2);const auto& ma=mechanism_report.rows.at(0);const auto& mb=mechanism_report.rows.at(1);
    REQUIRE(ma.auxiliary_seconds[4]);CHECK(*ma.auxiliary_seconds[4]==5.);REQUIRE(mb.auxiliary_seconds[4]);CHECK(*mb.auxiliary_seconds[4]==0.);
    REQUIRE(ma.auxiliary_seconds[5]);CHECK(*ma.auxiliary_seconds[5]==1.);REQUIRE(mb.auxiliary_seconds[5]);CHECK(*mb.auxiliary_seconds[5]==1.);
    CHECK(ma.known_auxiliary_seconds==Catch::Approx(base_aux.rows.at(0).known_auxiliary_seconds+6.));
    CHECK(mb.known_auxiliary_seconds==Catch::Approx(base_aux.rows.at(1).known_auxiliary_seconds+5.));
    CHECK(mechanism_report.rows.at(2).known_auxiliary_seconds==Catch::Approx(base_aux.rows.at(2).known_auxiliary_seconds));
    CHECK(mechanism_report.scheduled_mechanism_events==6);CHECK(mechanism_report.missing_mechanism_events==1);
    CHECK(mechanism_report.temperature_references==2);CHECK(mechanism_report.known_mechanism_seconds==Catch::Approx(15.));
    CHECK_FALSE(mb.configured_phase_sum_seconds);
    CHECK(mechanism_report.known_phase_seconds==Catch::Approx(base_aux.known_phase_seconds+11.));
    const auto mechanisms_json=nlohmann::json::parse(sla::export_variable_offline_json(supported,travel_vectors,{reference},both_aux,{},mechanisms));
    CHECK(mechanisms_json.at("layers").at(0).at("mechanism_events").size()==4);
    CHECK(mechanisms_json.at("layers").at(1).at("mechanism_events").size()==5);
    CHECK(mechanisms_json.at("summary").at("known_mechanism_s_subset_of_aux")==15.);
    CHECK_THROWS_AS(sla::parse_variable_mechanisms("PUMP,1,2,1,1,-,-,20\nPUMP,2,3,1,1,-,-,20"),SlicingError);
    CHECK_THROWS_AS(sla::parse_variable_mechanisms("RESIN_TEMP,1,2,1,3,-,-,25"),SlicingError);
    auto out_of_stack=mechanisms;out_of_stack.back().last=supported.sections.size()+1;
    CHECK_THROWS_AS(sla::inspect_variable_offline_plan(supported,travel_vectors,{reference},both_aux,{},out_of_stack),SlicingError);
    const auto work=sla::inspect_variable_work_statistics(supported,travel_vectors,{reference},both_aux,mechanisms);
    REQUIRE(work.layers.size()==supported.sections.size());CHECK(work.complete_layers+work.incomplete_layers==work.layers.size());
    CHECK(work.known_phase_seconds==Catch::Approx(mechanism_report.known_phase_seconds));
    CHECK(work.known_mechanism_seconds==Catch::Approx(mechanism_report.known_mechanism_seconds));
    CHECK(work.model_volume_mm3==Catch::Approx(supported.model_volume_mm3));CHECK(work.merged_volume_mm3==Catch::Approx(supported.merged_volume_mm3));
    size_t statistics_bytes=0,statistics_lines=0,visits=0,gaps=0;double path_length=0.,gap_length=0.;
    for(size_t i=0;i<work.layers.size();++i){
        const auto plan=sla::variable_laser_layer(supported,i,travel_vectors);const auto csv=plan.csv();const auto& row=work.layers[i];
        statistics_bytes+=csv.size();statistics_lines+=size_t(std::count(csv.begin(),csv.end(),'\n'))+(!csv.empty()&&csv.back()!='\n'?1:0);
        visits+=(plan.contours.size()+plan.hatches.size())*plan.geometry_passes;
        const auto neutral=sla::variable_neutral_travel(plan,false);gaps+=neutral.gaps;gap_length+=neutral.weighted_gap_mm;
        path_length+=plan.weighted_contour_length_mm()+plan.weighted_fill_length_mm();
        CHECK(row.layer==i+1);CHECK(row.csv_bytes==csv.size());CHECK(row.merged_area_mm2==Catch::Approx(supported.sections[i].merged_area_mm2));
        CHECK(row.input_complete==bool(mechanism_report.rows[i].configured_phase_sum_seconds));
    }
    CHECK(work.csv_bytes==statistics_bytes);CHECK(work.csv_lines==statistics_lines);CHECK(work.scan_visits==visits);CHECK(work.travel_gaps==gaps);
    CHECK(work.weighted_travel_mm==Catch::Approx(gap_length));CHECK(work.weighted_contour_mm+work.weighted_short_mm+work.weighted_regular_mm==Catch::Approx(path_length));
    CHECK(work.peak_area_mm2==Catch::Approx(supported.peak_area_mm2));
    CHECK(work.csv().find("neutral_vector_csv_lines,neutral_vector_csv_bytes")!=std::string::npos);
    CHECK_THROWS_AS(sla::inspect_variable_work_statistics(supported,travel_vectors,{reference},both_aux,mechanisms,[&](size_t i,size_t){return i<supported.sections.size()+1;}),SlicingError);
    const auto handoff_components=print.geometry_components();
    const auto handoff_combined=handoff_components.combined(true,true,true);
    REQUIRE_FALSE(handoff_components.model.empty());REQUIRE_FALSE(handoff_components.supports.empty());REQUIRE_FALSE(handoff_components.pad.empty());
    auto machine=sla::empty_laser_machine_profile("Synthetic machine");
    sla::edit_laser_machine_reference(machine,{"default","dir"},std::string("C:/synthetic-private-path.stl"));
    sla::edit_laser_machine_reference(machine,{"default","infilllaserpower"},std::string("0"));
    ScopedTemporaryFile original_source(".gcode");
    {std::ofstream out(original_source.string(),std::ios::binary);out<<"G5 L1\nG21\n;LAYER:1\n;TYPE:FILL\nG0 X1 Y2\nG1 X3 Y4\nG100\n";REQUIRE(bool(out));}
    const auto source=inspect_arc_sla_job(original_source.string());REQUIRE(source.layers.size()==1);
    ScopedTemporaryFile handoff_zip(".zip");sla::LaserHandoffSummary hs;
    {Zipper zip(handoff_zip.string(),Zipper::NO_COMPRESSION);hs=sla::export_laser_original_handoff(zip,handoff_components,supported,travel_vectors,{reference},both_aux,mechanisms,machine,source);zip.finalize();}
    CHECK(hs.layers==supported.sections.size());CHECK(hs.geometry_facets==handoff_combined.facets_count());CHECK(hs.machine_reference_included);CHECK(hs.source_evidence_included);
    struct HandoffReader{mz_zip_archive zip{};~HandoffReader(){if(zip.m_pState)close_zip_reader(&zip);}} hz;
    REQUIRE(open_zip_reader(&hz.zip,handoff_zip.string()));REQUIRE(mz_zip_reader_get_num_files(&hz.zip)==hs.files);
    auto read_handoff=[&](const std::string& name){
        const int id=mz_zip_reader_locate_file(&hz.zip,name.c_str(),nullptr,0);REQUIRE(id>=0);
        mz_zip_archive_file_stat st{};REQUIRE(mz_zip_reader_file_stat(&hz.zip,mz_uint(id),&st));
        std::string bytes(size_t(st.m_uncomp_size),'\0');REQUIRE(mz_zip_reader_extract_to_mem(&hz.zip,mz_uint(id),bytes.data(),bytes.size(),0));return bytes;
    };
    auto same_mesh=[&](const char* n,const TriangleMesh& mesh){
        const auto bytes=read_handoff(n);REQUIRE(bytes.size()==84+50*mesh.facets_count());
        ScopedTemporaryFile local(".stl");REQUIRE(mesh.write_binary(local.string().c_str()));
        std::ifstream in(local.string(),std::ios::binary);const std::string exact((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
        REQUIRE(exact.size()==bytes.size());CHECK(exact.substr(80)==bytes.substr(80));
    };
    same_mesh("model.stl",handoff_components.model);same_mesh("supports.stl",handoff_components.supports);same_mesh("pad.stl",handoff_components.pad);same_mesh("aligned-combined.stl",handoff_combined);
    CHECK(read_handoff("offline-plan.json")==sla::export_variable_offline_json(supported,travel_vectors,{reference},both_aux,{},mechanisms));
    CHECK(read_handoff("work-statistics.csv")==work.csv());
    const auto manifest=nlohmann::json::parse(read_handoff("handoff-manifest.json"));
    CHECK(manifest.at("notPrinterJob").get<bool>());CHECK_FALSE(manifest.at("device_protocol_verified").get<bool>());CHECK(manifest.at("geometry").size()==4);
    const auto reference_bank=sla::decode_laser_machine_bank(read_handoff("laser-reference.json"));REQUIRE(reference_bank.profiles.size()==1);
    CHECK_FALSE(reference_bank.profiles.at(0).fields.at({"default","dir"}).current);
    const auto evidence=nlohmann::json::parse(read_handoff("original-source-evidence.json"));CHECK(evidence.at("file_bytes")==source.file_size);CHECK_FALSE(evidence.at("coordinate_unit_verified").get<bool>());
    CHECK(mz_zip_reader_locate_file(&hz.zip,"print.gcode",nullptr,0)<0);
    ArcDraftConfig draft_config;draft_config.offset_x=1000.;draft_config.offset_y=1000.;draft_config.width=2000.;draft_config.height=2000.;
    ScopedTemporaryFile draft_zip(".zip");sla::VariableArcDraftSummary draft_summary;
    {Zipper zip(draft_zip.string(),Zipper::NO_COMPRESSION);draft_summary=sla::export_variable_arc_scan_draft(zip,supported,travel_vectors,draft_config);zip.finalize();}
    CHECK(draft_summary.layers==supported.sections.size());CHECK(draft_summary.visits==visits);CHECK(draft_summary.xy_records==2*visits);
    HandoffReader dz;REQUIRE(open_zip_reader(&dz.zip,draft_zip.string()));
    auto draft_entry=[&](const char* name){
        const int id=mz_zip_reader_locate_file(&dz.zip,name,nullptr,0);REQUIRE(id>=0);mz_zip_archive_file_stat st{};
        REQUIRE(mz_zip_reader_file_stat(&dz.zip,mz_uint(id),&st));std::string out(size_t(st.m_uncomp_size),'\0');
        REQUIRE(mz_zip_reader_extract_to_mem(&dz.zip,mz_uint(id),out.data(),out.size(),0));return out;
    };
    const auto draft_raw=draft_entry("scan-draft.gcode.txt");const auto draft_manifest=nlohmann::json::parse(draft_entry("arc-draft-manifest.json"));
    CHECK(draft_raw.size()==draft_summary.bytes);CHECK(draft_manifest.at("notPrinterJob").get<bool>());CHECK_FALSE(draft_manifest.at("device_protocol_verified").get<bool>());
    CHECK(draft_manifest.at("roundtrip_legacy_parser_verified").get<bool>());CHECK(mz_zip_reader_locate_file(&dz.zip,"print.gcode",nullptr,0)<0);
    ScopedTemporaryFile draft_source(".txt");{std::ofstream out(draft_source.string(),std::ios::binary);out<<draft_raw;}
    const auto parsed_draft=inspect_arc_sla_job(draft_source.string());CHECK_FALSE(parsed_draft.observed_terminal_at_end);CHECK(parsed_draft.observed_terminal_tags==0);
    for(size_t i=0;i<supported.sections.size();++i){
        const auto plan=sla::variable_laser_layer(supported,i,travel_vectors);const auto decoded=read_arc_sla_layer(draft_source.string(),parsed_draft,i);size_t ix=0;
        auto expected=[&](const auto& s){REQUIRE(ix+1<decoded.records.size());const auto& a=decoded.records[ix++];const auto& b=decoded.records[ix++];
            CHECK_FALSE(a.g1);CHECK(b.g1);CHECK(a.x==Catch::Approx(std::llround((s.start.x()+1000.)*1000.)/1000.));
            CHECK(a.y==Catch::Approx(std::llround((s.start.y()+1000.)*1000.)/1000.));CHECK(b.x==Catch::Approx(std::llround((s.end.x()+1000.)*1000.)/1000.));CHECK(b.y==Catch::Approx(std::llround((s.end.y()+1000.)*1000.)/1000.));};
        for(size_t pass=0;pass<plan.geometry_passes;++pass){for(const auto& r:plan.contours)expected(r);for(const auto& r:plan.hatches)expected(r);}
        CHECK(ix==decoded.records.size());
    }
    ScopedTemporaryFile draft_cancel(".zip");{Zipper zip(draft_cancel.string(),Zipper::NO_COMPRESSION);
       CHECK_THROWS_AS(sla::export_variable_arc_scan_draft(zip,supported,travel_vectors,draft_config,[](size_t,size_t){return false;}),SlicingError);}
    std::ostringstream frame_fixture;frame_fixture.imbue(std::locale::classic());frame_fixture<<"G5 L"<<supported.sections.size()<<"\nG5 H50\nG21\n"<<std::fixed<<std::setprecision(3);
    size_t template_visits=0;
    for(size_t i=0;i<supported.sections.size();++i){
        const auto groups=sla::variable_arc_frame_native_groups(supported,i,travel_vectors);REQUIRE_FALSE(groups.empty());
        frame_fixture<<";LAYER:"<<i+1<<"\nG0 F200 Z"<<supported.schedule.layers[i].top_mm<<"\nG4 S3\n";
        for(size_t g=0;g<groups.size();++g){
            frame_fixture<<"G0 X1.000 Y2.000\n;TYPE:"<<groups[g].label<<"\nG1 X3.000 Y4.000 E9 F100\n";
            if(groups[g].label=="WALL-OUTER"&&g+1<groups.size()&&groups[g+1].label=="FILL")frame_fixture<<"G6 Y\n";
            template_visits+=groups[g].segments.size();
        }
    }
    frame_fixture<<"G100\n";const auto frame_source_bytes=frame_fixture.str();ScopedTemporaryFile frame_fixture_path(".gcode");
    {std::ofstream out(frame_fixture_path.string(),std::ios::binary);out<<frame_source_bytes;}
    ArcDraftConfig frame_map;frame_map.scale=1000.;frame_map.offset_x=frame_map.offset_y=500000.;frame_map.width=frame_map.height=1000000.;
    ScopedTemporaryFile frame_zip(".zip");sla::VariableArcFrameSummary frame_summary;
    {Zipper zip(frame_zip.string(),Zipper::NO_COMPRESSION);frame_summary=sla::export_variable_arc_frame_candidate(zip,supported,travel_vectors,frame_map,0.,frame_fixture_path.string());zip.finalize();}
    CHECK(frame_summary.layers==supported.sections.size());CHECK(frame_summary.visits==template_visits);HandoffReader fz;REQUIRE(open_zip_reader(&fz.zip,frame_zip.string()));
    auto frame_entry=[&](const char* name){const int id=mz_zip_reader_locate_file(&fz.zip,name,nullptr,0);REQUIRE(id>=0);mz_zip_archive_file_stat st{};
        REQUIRE(mz_zip_reader_file_stat(&fz.zip,mz_uint(id),&st));std::string out(size_t(st.m_uncomp_size),'\0');REQUIRE(mz_zip_reader_extract_to_mem(&fz.zip,mz_uint(id),out.data(),out.size(),0));return out;};
    const auto frame_data=frame_entry("arc-template-candidate.gcode.txt");const auto manifest_frame=nlohmann::json::parse(frame_entry("arc-template-manifest.json"));
    CHECK(manifest_frame.at("source_literal_frame_preserved").get<bool>());CHECK(manifest_frame.at("notPrinterJob").get<bool>());
    CHECK_FALSE(manifest_frame.at("device_protocol_verified").get<bool>());CHECK(frame_data.size()==frame_summary.bytes);
    ScopedTemporaryFile frame_readback(".txt");{std::ofstream out(frame_readback.string(),std::ios::binary);out<<frame_data;}
    const auto src_frame=inspect_arc_sla_job(frame_fixture_path.string()),readback_frame=inspect_arc_sla_job(frame_readback.string());
    CHECK(readback_frame.observed_terminal_at_end);CHECK(readback_frame.layer_xy_records==2*template_visits);
    for(size_t i=0;i<supported.sections.size();++i){
        const auto a=inspect_arc_frame_layer(frame_fixture_path.string(),src_frame,i),b=inspect_arc_frame_layer(frame_readback.string(),readback_frame,i);
        CHECK(arc_frame_controls_equal(a,b));CHECK(arc_frame_geometry_equal(b,sla::variable_arc_frame_native_groups(supported,i,travel_vectors),frame_map));
    }
    {std::ifstream in(frame_fixture_path.string(),std::ios::binary);CHECK(std::string((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>())==frame_source_bytes);}
    ScopedTemporaryFile mismatched_frame(".zip");{Zipper zip(mismatched_frame.string(),Zipper::NO_COMPRESSION);
        CHECK_THROWS_AS(sla::export_variable_arc_frame_candidate(zip,supported,travel_vectors,frame_map,1.,frame_fixture_path.string()),SlicingError);}


    ScopedTemporaryFile canceled_handoff(".zip");{Zipper zip(canceled_handoff.string(),Zipper::NO_COMPRESSION);
       CHECK_THROWS_AS(sla::export_laser_original_handoff(zip,handoff_components,supported,travel_vectors,{reference},both_aux,mechanisms,machine,source,[](size_t,size_t){return false;}),SlicingError);}







}

TEST_CASE("Plate local variable SLA analysis settings survive actual native two plate project archive","[Model][SLA]")
{
    using namespace Slic3r::sla;
    VariableWorkspaceState a,b;
    a.layers.max_mm=.1;a.layers.quality=.81;a.layers.zones={{.5,1.2,.03}};
    a.vectors.spacing_mm=.7;a.vectors.angle_degrees=35.;a.vectors.alternate=true;a.vectors.density_percent=77.;
    a.vectors.contour_passes=2;a.vectors.contour_gap_mm=.3;a.vectors.short_threshold_mm=4.;a.vectors.first_layer_passes=3;
    a.profiles="A,0.05,2,0,10,25,8\nN,0.03,3,40,12,20,9";
    a.auxiliary="A,0,-,2,1,3,0,1,2,2";
    a.overrides="2,3,4,2,0,20,25,10";a.vectors.overrides=parse_variable_overrides(a.overrides);
    a.segment_profiles="N,0,5,25,10";a.vectors.segment_profiles=parse_variable_segment_profiles(a.segment_profiles);a.vectors.short_threshold_mm=2.;
    a.travel_reference="20,0.1,0.02,0.03";a.vectors.travel_reference=parse_variable_travel_reference(a.travel_reference);
    a.mechanism_reference="SCRAPER,1,2,2,3,2,1,-";
    b.layers.quality=.23;b.vectors.concentric=true;b.vectors.spacing_mm=1.1;b.profiles="";
    const auto first=encode_variable_workspace(a),second=encode_variable_workspace(b);
    CHECK(first!=second);CHECK(encode_variable_workspace(decode_variable_workspace(first))==first);
    CHECK(decode_variable_workspace(first).auxiliary==a.auxiliary);
    auto legacy=nlohmann::json::parse(first);legacy["version"]=1;legacy.erase("auxiliary");legacy.erase("overrides");legacy.erase("segment_profiles");legacy.erase("travel_reference");legacy.erase("mechanism_reference");
    auto v2=nlohmann::json::parse(first);v2["version"]=2;v2.erase("overrides");v2.erase("segment_profiles");v2.erase("travel_reference");v2.erase("mechanism_reference");CHECK(decode_variable_workspace(v2.dump()).auxiliary==a.auxiliary);CHECK(decode_variable_workspace(v2.dump()).overrides.empty());
    CHECK(decode_variable_workspace(legacy.dump()).auxiliary.empty());
    CHECK(decode_variable_workspace(legacy.dump()).profiles==a.profiles);
    CHECK(decode_variable_workspace(first).profiles==a.profiles);CHECK(decode_variable_workspace(second).vectors.concentric);
    CHECK(decode_variable_workspace("").layers.quality==Catch::Approx(.65));
    CHECK_FALSE(valid_variable_workspace("{\"version\":2}"));CHECK_FALSE(valid_variable_workspace(std::string(variable_workspace_max_bytes+1,'x')));
    auto invalid=a;invalid.layers.zones.push_back({.9,1.5,.05});CHECK_THROWS_AS(encode_variable_workspace(invalid),SlicingError);
    invalid=a;invalid.vectors.grid=true;CHECK_THROWS_AS(encode_variable_workspace(invalid),SlicingError);
    invalid=a;invalid.profiles="N,0.05,2,30,0,25,8";CHECK_THROWS_AS(encode_variable_workspace(invalid),SlicingError);
    Model model;
    auto* o1=model.add_object();o1->add_volume(make_cube(10.,10.,5.),ModelVolumeType::MODEL_PART,false);o1->add_instance()->set_offset(Vec3d(25.,25.,0.));
    auto* o2=model.add_object();o2->add_volume(make_cube(8.,8.,4.),ModelVolumeType::MODEL_PART,false);o2->add_instance()->set_offset(Vec3d(65.,25.,0.));
    ScopedSlic3rTemporaryDir temp("entropy_sla_variable_plate_state");model.set_backup_path((temp.path()/"backup").string());
    DynamicPrintConfig cfg=DynamicPrintConfig::full_print_config();cfg.set_key_value("printer_technology",new ConfigOptionEnum<PrinterTechnology>(ptSLA));
    PlateData pa,pb;pa.plate_index=0;pb.plate_index=1;pa.plate_name="First";pb.plate_name="Second";
    pa.objects_and_instances.emplace_back(0,0);pb.objects_and_instances.emplace_back(1,0);
    pa.variable_sla_workspace=first;pb.variable_sla_workspace=second;
    const auto path=(temp.path()/"plate-laser.3mf").string();
    StoreParams store;store.path=path;store.model=&model;store.config=&cfg;store.plate_data_list={&pa,&pb};store.strategy=SaveStrategy::Zip64|SaveStrategy::Silence;
    REQUIRE(store_bbs_3mf(store));
    Model reopened;reopened.set_backup_path((temp.path()/"loaded-backup").string());DynamicPrintConfig loaded;
    ConfigSubstitutionContext context{ForwardCompatibilitySubstitutionRule::Enable};PlateDataPtrs plates;std::vector<Preset*> presets;
    ScopeGuard cleanup([&]{release_PlateData_list(plates);for(auto* preset:presets)delete preset;});
    bool bbl=false,orca=false;Semver version;
    REQUIRE(load_bbs_3mf(path.c_str(),&loaded,&context,&reopened,&plates,&presets,&bbl,&orca,&version,nullptr,LoadStrategy::LoadModel|LoadStrategy::LoadConfig));
    REQUIRE(plates.size()==2);CHECK(plates[0]->variable_sla_workspace==first);CHECK(plates[1]->variable_sla_workspace==second);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).layers.zones.front().top_mm==Catch::Approx(1.2));
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).profiles.find("2,0,10")!=std::string::npos);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).auxiliary==a.auxiliary);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).overrides==a.overrides);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).segment_profiles==a.segment_profiles);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).travel_reference==a.travel_reference);
    CHECK(decode_variable_workspace(plates[0]->variable_sla_workspace).mechanism_reference==a.mechanism_reference);
    auto v5=nlohmann::json::parse(first);v5["version"]=5;v5.erase("mechanism_reference");CHECK(decode_variable_workspace(v5.dump()).mechanism_reference.empty());
    auto v4=nlohmann::json::parse(first);v4["version"]=4;v4.erase("travel_reference");v4.erase("mechanism_reference");CHECK(decode_variable_workspace(v4.dump()).travel_reference.empty());
    auto v3=nlohmann::json::parse(first);v3["version"]=3;v3.erase("segment_profiles");v3.erase("travel_reference");v3.erase("mechanism_reference");CHECK(decode_variable_workspace(v3.dump()).segment_profiles.empty());
    REQUIRE(decode_variable_workspace(plates[0]->variable_sla_workspace).vectors.overrides.size()==1);
    CHECK(decode_variable_workspace(plates[1]->variable_sla_workspace).vectors.concentric);
    CHECK_FALSE(loaded.has("entropy_variable_sla_workspace_v1"));CHECK_FALSE(plates[0]->config.has("entropy_variable_sla_workspace_v1"));
    REQUIRE(reopened.objects.size()==2);
}


TEST_CASE("Independent laser machine profile preserves all original reference fields and local edits","[Model][SLA]")
{
    using namespace Slic3r::sla;
    const std::string original="[default]\ninfilllaserpower=0\nPumpingenable=2\ndir=\nfuture_option=opaque\n[other]\nraw_key=unknown-enum\n";
    ScopedTemporaryFile cfg(".cfg");
    {std::ofstream out(cfg.string(),std::ios::binary);out<<original;REQUIRE(bool(out));}
    auto p=import_laser_machine_profile(inspect_arc_factory_cfg(cfg.string()),"Synthetic reference");
    REQUIRE(p.fields.size()==73);
    REQUIRE(p.fields.at({"default","infilllaserpower"}).reference);CHECK(*p.fields.at({"default","infilllaserpower"}).reference=="0");
    CHECK_FALSE(p.fields.at({"default","linespacing"}).current);
    REQUIRE(p.fields.at({"default","dir"}).current);CHECK(p.fields.at({"default","dir"}).current->empty());
    CHECK(p.fields.at({"default","Pumpingenable"}).current==std::optional<std::string>("2"));
    CHECK(p.fields.at({"other","raw_key"}).current==std::optional<std::string>("unknown-enum"));
    edit_laser_machine_reference(p,{"default","infilllaserpower"},std::string("12.5"));
    CHECK(p.fields.at({"default","infilllaserpower"}).current==std::optional<std::string>("12.5"));CHECK(p.fields.at({"default","infilllaserpower"}).reference==std::optional<std::string>("0"));
    CHECK_THROWS(edit_laser_machine_reference(p,{"default","infilllaserpower"},std::string("nan")));
    CHECK_THROWS(edit_laser_machine_reference(p,{"default","infilllaserpower"},std::string("10\n20")));
    CHECK_THROWS(edit_laser_machine_reference(p,{"default","future_option"},std::string("changed")));
    edit_laser_machine_reference(p,{"default","linespacing"},std::string("0"));
    REQUIRE(p.fields.at({"default","linespacing"}).current);CHECK(*p.fields.at({"default","linespacing"}).current=="0");
    auto other=empty_laser_machine_profile("Second profile");edit_laser_machine_reference(other,{"default","infilllaserpower"},std::string("6"));
    LaserMachineBank bank{{p,other},0};const auto encoded=encode_laser_machine_bank(bank);const auto reopened=decode_laser_machine_bank(encoded);
    CHECK(encode_laser_machine_bank(reopened)==encoded);CHECK(reopened.profiles.at(1).fields.at({"default","infilllaserpower"}).current==std::optional<std::string>("6"));
    auto malformed=nlohmann::json::parse(encoded);malformed["profiles"][0]["fields"].push_back(malformed["profiles"][0]["fields"].at(0));CHECK_THROWS(decode_laser_machine_bank(malformed.dump()));
    restore_laser_machine_reference(p);CHECK(p.fields.at({"default","infilllaserpower"}).current==std::optional<std::string>("0"));CHECK_FALSE(p.fields.at({"default","linespacing"}).current);
    CHECK(p.fields.at({"default","future_option"}).current==std::optional<std::string>("opaque"));
    std::ifstream in(cfg.string(),std::ios::binary);std::string unchanged((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());CHECK(unchanged==original);
    {std::ofstream out(cfg.string(),std::ios::binary|std::ios::trunc);out<<"[default]\nrepeatlayer1=1\nrepeatlayer1=2\n";}
    CHECK_THROWS(import_laser_machine_profile(inspect_arc_factory_cfg(cfg.string()),"Duplicate source"));
}


TEST_CASE("Original ARC sample comparison distinguishes raw fields and geometry without inferring layer alignment", "[Model][SLA]")
{
    const auto dir=boost::filesystem::temp_directory_path()/boost::filesystem::unique_path("arc-diff-%%%%-%%%%");
    boost::filesystem::create_directories(dir);
    ScopeGuard cleanup([&]{boost::system::error_code error;boost::filesystem::remove_all(dir,error);});
    const auto base=dir/"base.gcode",variant=dir/"variant.gcode",shorter=dir/"shorter.gcode";
    const std::string first="G5 L3\nG5 H10\n;LAYER:1\n;TYPE:FILL\nG0 X1 Y2 E2 F3\nG1 X3 Y4\n"
        ";LAYER:2\n;TYPE:FILL\nG0 X4 Y5\nG1 X5 Y6 E4 F6\n;LAYER:3\nG0 X7 Y8\nG1 X9\nG100\n";
    std::string second=first;second.replace(second.find("E2 F3"),5,"E7 F8");second.replace(second.find("X5 Y6"),5,"X5 Y9");
    const std::string short_source="G5 L1\nG5 H20\n;LAYER:1\nG0 X1 Y2\nG1 X3 Y4\nG100\n";
    auto write=[](const auto& p,const auto& s){std::ofstream f(std::filesystem::u8path(p.string()),std::ios::binary);f<<s;};
    auto read=[](const auto& p){std::ifstream f(std::filesystem::u8path(p.string()),std::ios::binary);return std::string((std::istreambuf_iterator<char>(f)),std::istreambuf_iterator<char>());};
    write(base,first);write(variant,second);write(shorter,short_source);
    const auto comparison=compare_arc_sla_jobs(base.string(),variant.string());
    REQUIRE_FALSE(comparison.canceled);REQUIRE(comparison.comparable_layers);
    CHECK(comparison.equal_xy_layers==1);CHECK(comparison.different_xy_layers==1);CHECK(comparison.incomplete_xy_layers==1);CHECK(comparison.first_different_layer==2);
    CHECK(comparison.reference.raw_reference_counts.at("G5 H (header)").at("H10")==1);
    CHECK(comparison.variant.raw_reference_counts.at("G0 XY E/F").at("E7 F8")==1);
    CHECK(comparison.reference.raw_reference_counts.at("G1 XY E/F").at("E4 F6")==1);
    const auto unmatched=compare_arc_sla_jobs(base.string(),shorter.string());
    CHECK_FALSE(unmatched.comparable_layers);CHECK(unmatched.equal_xy_layers==0);CHECK(unmatched.different_xy_layers==0);
    CHECK(unmatched.variant.raw_reference_counts.at("G5 H (header)").at("H20")==1);
    CHECK(compare_arc_sla_jobs(base.string(),variant.string(),[](uint64_t d,uint64_t){return d<2000;}).canceled);
    CHECK(read(base)==first);CHECK(read(variant)==second);CHECK(read(shorter)==short_source);
}

TEST_CASE("ARC offline scan writer keeps exact raw geometry and reference token boundaries","[Model][SLA]")
{
    ArcDraftConfig config;ArcScanDraftWriter writer(2,config);
    writer.begin_layer(.05,.05);writer.add(1.2344,2.3456,3.4564,4.5676,ArcDraftRole::Contour);
    writer.add(10.,11.,12.,13.,ArcDraftRole::Fill);writer.begin_layer(.1,.05);
    writer.add(1.,2.,1.0001,2.0001,ArcDraftRole::ShortFill);
    const auto draft=writer.finish();CHECK(draft.find("G0 X1.234 Y2.346\nG1 X3.456 Y4.568 E40 F1000")!=std::string::npos);
    CHECK(draft.find("G1 X1.000 Y2.000 E30 F1000")!=std::string::npos);CHECK(draft.find("G100")==std::string::npos);CHECK(writer.layers()[1].collapsed_visits==1);
    CHECK(writer.visits()==3);CHECK_THROWS(writer.finish());
    ArcScanDraftWriter rejected(1,config);rejected.begin_layer(.05,.05);CHECK_THROWS(rejected.add(-1.,1.,2.,3.,ArcDraftRole::Fill));
    config.first.f=0;CHECK_THROWS(validate_arc_draft_config(config));
}

TEST_CASE("ARC template frame roundtrips CRLF and preserves control literals across new scan groups","[Model][SLA]")
{
    const std::string source=";LAYER:1\r\nG0 F200 Z0.100\r\nG4 S6\r\nG0 X1.000 Y2.000 E40 F1000\r\n;TYPE:WALL-INNER\r\nG1 X3.000 Y4.000\r\n"
        "G0 X5.000 Y6.000\r\n;TYPE:WALL-OUTER\r\nG1 X7.000 Y8.000\r\nG6 Y\r\nG0 X2.000 Y3.000\r\n;TYPE:FILL\r\nG1 X4.000 Y5.000 E30 F1000\r\nG100\r\n";
    const auto frame=parse_arc_frame_layer(source,1);REQUIRE(frame.groups.size()==3);CHECK(frame.reconstruct_original()==source);
    CHECK(frame.groups[0].start_reference==" E40 F1000");CHECK(frame.groups[1].separator=="G6 Y\r\n");CHECK(frame.groups[2].first_scan_reference==" E30 F1000");
    ArcDraftConfig config;
    std::vector<ArcFrameDraftGroup> target={{"WALL-INNER",{{{10,10,11,11}},{{11,11,12,12}}}},{"WALL-OUTER",{{{20,20,21,21}}}},{"FILL",{{{30,30,31,31}}}}};
    const auto candidate=recompose_arc_frame_layer(frame,target,config,.1,0.);
    const auto parsed=parse_arc_frame_layer(candidate,1);CHECK(arc_frame_controls_equal(frame,parsed));CHECK(arc_frame_geometry_equal(parsed,target,config));CHECK(parsed.xy_records==8);
    CHECK_THROWS(recompose_arc_frame_layer(frame,target,config,.2,0.));
    auto wrong=target;wrong[1].label="FILL";CHECK_THROWS(recompose_arc_frame_layer(frame,wrong,config,.1,0.));
    auto unsafe=target;unsafe[0].segments[0][2]=10.;unsafe[0].segments[0][3]=10.;CHECK_THROWS(recompose_arc_frame_layer(frame,unsafe,config,.1,0.));
}


TEST_CASE("Observed ARC recipe generates independent fixed native grid and verified complete candidate","[Model][SLA]")
{
    std::ostringstream recipe_fixture;recipe_fixture.imbue(std::locale::classic());recipe_fixture<<"G5 L23\nG5 H50\nG21\nG90\nG30 P1 S2\nG28 P0\nG0 F400 P0.0\nG28 E0 Z0\nG5 H100\nG6 L0.5 S1 O2 C3\n"<<std::fixed<<std::setprecision(3);
    for(size_t k=1;k<=23;++k){
        recipe_fixture<<";LAYER:"<<k<<'\n';
        if(k==1)recipe_fixture<<"G0 F100 Z6.100\nG4 S1\nG0 F200 E15\nG0 F200 E-2\nG0 F100 Z0.100\nG4 S2\nG29 F3\nG4 S4\n";
        else{recipe_fixture<<"G0 F100 Z"<<(.1+(k-1)*.05)<<'\n';if((k-1)%11==0)recipe_fixture<<"G30 P1 S2\n";
            recipe_fixture<<"G4 S2\nG29 F3\nG4 S1\nG0 F200 E"<<(k%2? -2:15)<<"\nG4 S4\n";}
        recipe_fixture<<"G0 X1 Y2"<<(k==1?" E4 F10":"")<<"\n;TYPE:WALL-INNER\nG1 X3 Y4"<<(k==1?"":" E7 F20")<<"\n"
            "G0 X4 Y5\n;TYPE:WALL-OUTER\nG1 X5 Y6\nG6 Y\nG0 X7 Y8\n;TYPE:FILL\nG1 X9 Y10"<<(k==1?"":" E8 F30")<<'\n';
        if(k==1)recipe_fixture<<"G5 H50\n";if(k==23)recipe_fixture<<"G0 Z1.7\nG28 E0 Z0\nG92 Z0.0\nG28 P0\nG100\n";
    }
    const auto recipe_fixture_bytes=recipe_fixture.str();
    ScopedTemporaryFile original(".gcode");{std::ofstream out(original.string(),std::ios::binary);out<<recipe_fixture_bytes;}
    const auto recipe=extract_arc_reference_recipe(original.string());CHECK(recipe.verified_source_layers==23);CHECK(recipe.verified_source_groups==69);CHECK(recipe.step_mm==Catch::Approx(.05));
    const auto nominal=sla::plan_arc_reference_grid(.31,.05);REQUIRE(nominal.layers.size()==6);
    CHECK(nominal.total_height_mm==Catch::Approx(.35));CHECK(nominal.layers.back().sample_mm==Catch::Approx(.305));
    CHECK_THROWS(sla::plan_arc_reference_grid(.31,.10));
    sla::VariableSLAGeometrySnapshot snapshot;sla::VariableSLAObjectSnapshot object;
    object.shell=make_cube(4,4,.31);object.bed=object.shell.bounding_box().min.z();object.instances.push_back({Point(0,0),0.});
    snapshot.objects.push_back(std::move(object));sla::VariableLaserOptions vectors;vectors.spacing_mm=.2;vectors.contour_gap_mm=.1;vectors.density_percent=100.;vectors.contour_passes=2;
    ArcDraftConfig config;ScopedTemporaryFile candidate(".zip");sla::ArcRecipeExportSummary summary;
    {Zipper zip(candidate.string(),Zipper::NO_COMPRESSION);summary=sla::export_arc_reference_recipe_candidate(zip,snapshot,vectors,config,original.string());zip.finalize();}
    CHECK(summary.source_layers==23);CHECK(summary.target_layers==6);CHECK(summary.actual_height_mm==Catch::Approx(.31));CHECK(summary.nominal_height_mm==Catch::Approx(.35));
    struct RecipeReader{mz_zip_archive zip{};~RecipeReader(){if(zip.m_pState)close_zip_reader(&zip);}} reader;
    REQUIRE(open_zip_reader(&reader.zip,candidate.string()));
    auto entry=[&](const char* name){const int id=mz_zip_reader_locate_file(&reader.zip,name,nullptr,0);REQUIRE(id>=0);mz_zip_archive_file_stat st{};
        REQUIRE(mz_zip_reader_file_stat(&reader.zip,mz_uint(id),&st));std::string bytes(size_t(st.m_uncomp_size),'\0');REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip,mz_uint(id),bytes.data(),bytes.size(),0));return bytes;};
    const auto candidate_bytes=entry("arc-reference-recipe.gcode.txt");const auto meta=nlohmann::json::parse(entry("arc-reference-recipe-manifest.json"));
    CHECK(meta.at("notPrinterJob").get<bool>());CHECK_FALSE(meta.at("device_protocol_verified").get<bool>());CHECK(meta.at("complete_lexical_readback_verified").get<bool>());
    ScopedTemporaryFile readback(".txt");{std::ofstream out(readback.string(),std::ios::binary);out<<candidate_bytes;}const auto parsed=inspect_arc_sla_job(readback.string());
    CHECK(parsed.declared_layers==6);CHECK(parsed.layer_xy_records==2*summary.visits);CHECK(parsed.observed_terminal_at_end);
    double actual=0.;const auto stack=sla::arc_reference_sections_from_snapshot(snapshot,.05,actual);REQUIRE(stack.sections.size()==6);
    for(size_t i=0;i<stack.sections.size();++i){const auto groups=sla::arc_recipe_order_groups(sla::variable_arc_frame_native_groups(stack,i,vectors));
        const auto f=inspect_arc_frame_layer(readback.string(),parsed,i);CHECK(arc_frame_controls_equal(f,recipe.frame(i+1,6,groups)));CHECK(arc_frame_geometry_equal(f,groups,config));}
    {std::ifstream in(original.string(),std::ios::binary);CHECK(std::string((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>())==recipe_fixture_bytes);}
    auto corrupt=recipe_fixture_bytes;const auto change=corrupt.find("G4 S2",corrupt.find(";LAYER:5\n"));REQUIRE(change!=std::string::npos);corrupt.replace(change,5,"G4 S7");
    ScopedTemporaryFile invalid(".gcode");{std::ofstream out(invalid.string(),std::ios::binary);out<<corrupt;}
    CHECK_THROWS(extract_arc_reference_recipe(invalid.string()));
}
