#include <map>
#include <tuple>
#include "SLAPrint.hpp"
#include "SLA/VariableSLAGeometrySnapshot.hpp"
#include "SLA/OfficialCycleEstimate.hpp"
#include "PrintConfig.hpp"
#include "SLA/SupportTree.hpp"
#include "SLA/Pad.hpp"
#include "Point.hpp"
#include "Model.hpp"
#include "ObjectID.hpp"
#include "Config.hpp"
#include "PrintBase.hpp"
#include "SLA/SupportPoint.hpp"
#include "ExPolygon.hpp"
#include "Tesselate.hpp"
#include "ClipperUtils.hpp"
#include "BoundingBox.hpp"
#include "SLA/Hollowing.hpp"
#include "TriangleMeshSlicer.hpp"
#include "SLAPrintSteps.hpp"
#include "MeshBoolean.hpp"

#include "Geometry.hpp"
#include "MTUtils.hpp"
#include "Thread.hpp"
#include "libslic3r.h"
#include "Utils.hpp"

#include <mutex>
#include <Eigen/Geometry>
#include <cassert>
#include <algorithm>
#include <set>
#include <cstddef>
#include <array>
#include <cmath>
#include <exception>
#include <unordered_set>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <locale>

#include <tbb/parallel_for.h>
#include <boost/filesystem/path.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/nowide/fstream.hpp>
#include <boost/log/trivial.hpp>
#include <vector>
#include <utility>

// #define SLAPRINT_DO_BENCHMARK

#ifdef SLAPRINT_DO_BENCHMARK
#include <libnest2d/tools/benchmark.h>
#endif

#include "I18N.hpp"
#include "PlaceholderParser.hpp"

namespace Slic3r { class Polygon; }

//! macro used to mark string used at localization,
//! return same string
#define L(s) Slic3r::I18N::translate(s)

namespace Slic3r {

namespace sla {
[[noreturn]] void bad_official_profile(const char* key)
{
    throw SlicingError(I18N::translate("Invalid or missing official SLA timing profile: ")+std::string(key));
}
}


bool is_zero_elevation(const SLAPrintObjectConfig &c)
{
    return c.pad_enable.getBool() && c.pad_around_object.getBool();
}

bool sla_branching_tree_selected(const SLAPrintObjectConfig& c)
{
    return c.support_tree_type.value==slastBranching;
}
double sla_support_head_front_diameter(const SLAPrintObjectConfig& c)
{
    return sla_branching_tree_selected(c)?c.branchingsupport_head_front_diameter.getFloat():c.support_head_front_diameter.getFloat();
}
double sla_support_object_elevation(const SLAPrintObjectConfig& c)
{
    return sla_branching_tree_selected(c)?c.branchingsupport_object_elevation.getFloat():c.support_object_elevation.getFloat();
}

// Compile the argument for support creation from the static print config.
sla::SupportTreeConfig make_support_cfg(const SLAPrintObjectConfig& c)
{
    sla::SupportTreeConfig scfg;

    scfg.enabled = c.supports_enable.getBool();
    scfg.head_front_radius_mm = 0.5*c.support_head_front_diameter.getFloat();
    double pillar_r = 0.5 * c.support_pillar_diameter.getFloat();
    scfg.head_back_radius_mm = pillar_r;
    scfg.head_fallback_radius_mm =
        0.01 * c.support_small_pillar_diameter_percent.getFloat() * pillar_r;
    scfg.head_penetration_mm = c.support_head_penetration.getFloat();
    scfg.head_width_mm = c.support_head_width.getFloat();
    scfg.object_elevation_mm = is_zero_elevation(c) ?
                                   0. : c.support_object_elevation.getFloat();
    scfg.bridge_slope = c.support_critical_angle.getFloat() * PI / 180.0 ;
    scfg.max_bridge_length_mm = c.support_max_bridge_length.getFloat();
    scfg.max_pillar_link_distance_mm = c.support_max_pillar_link_distance.getFloat();
    scfg.crossbrace_diameter_percent = std::clamp(c.support_crossbrace_diameter_percent.getInt(),100,150);
    const int style=c.support_native_pillar_style.getInt();scfg.native_pillar_style=style>=0&&style<=3?style:0;
    const int head_shape=c.support_native_head_shape.getInt();scfg.native_head_shape=head_shape>=0&&head_shape<=4?head_shape:0;
    // Invalid or old-version metadata never partially changes the tree.
    sla::parse_crossbrace_width_overrides(c.support_crossbrace_width_overrides.value,scfg.crossbrace_width_overrides);
    sla::parse_manual_crossbrace_links(c.support_manual_crossbrace_links.value,scfg.manual_crossbrace_links);
    scfg.mini_support_metadata_valid=sla::parse_mini_support_requests(c.support_manual_mini_links.value,scfg.manual_mini_supports);
    scfg.head_width_metadata_valid=sla::parse_head_width_requests(c.support_manual_head_widths.value,scfg.manual_head_widths);
    sla::parse_crossbrace_suppressions(c.support_crossbrace_suppressions.value,scfg.crossbrace_suppressions);
    switch(c.support_pillar_connection_mode.getInt()) {
    case slapcmZigZag:
        scfg.pillar_connection_mode = sla::PillarConnectionMode::zigzag; break;
    case slapcmCross:
        scfg.pillar_connection_mode = sla::PillarConnectionMode::cross; break;
    case slapcmDynamic:
        scfg.pillar_connection_mode = sla::PillarConnectionMode::dynamic; break;
    }
    scfg.ground_facing_only = c.support_buildplate_only.getBool();
    scfg.pillar_widening_factor = c.support_pillar_widening_factor.getFloat();
    scfg.base_radius_mm = 0.5*c.support_base_diameter.getFloat();
    scfg.base_height_mm = c.support_base_height.getFloat();
    scfg.pillar_base_safety_distance_mm =
        c.support_base_safety_distance.getFloat() < EPSILON ?
            scfg.safety_distance_mm : c.support_base_safety_distance.getFloat();

    scfg.max_bridges_on_pillar = unsigned(c.support_max_bridges_on_pillar.getInt());
    scfg.max_weight_on_model_support=c.support_max_weight_on_model.getFloat();
    scfg.native_branching_tree=sla_branching_tree_selected(c);
    if(scfg.native_branching_tree){
        scfg.head_front_radius_mm=.5*c.branchingsupport_head_front_diameter.getFloat();
        const double r=.5*c.branchingsupport_pillar_diameter.getFloat();
        scfg.head_back_radius_mm=r;
        scfg.head_fallback_radius_mm=.01*c.branchingsupport_small_pillar_diameter_percent.getFloat()*r;
        scfg.head_penetration_mm=c.branchingsupport_head_penetration.getFloat();
        scfg.head_width_mm=c.branchingsupport_head_width.getFloat();
        scfg.object_elevation_mm=is_zero_elevation(c)?0.:c.branchingsupport_object_elevation.getFloat();
        scfg.bridge_slope=c.branchingsupport_critical_angle.getFloat()*PI/180.;
        scfg.max_bridge_length_mm=c.branchingsupport_max_bridge_length.getFloat();
        scfg.max_pillar_link_distance_mm=c.branchingsupport_max_pillar_link_distance.getFloat();
        switch(c.branchingsupport_pillar_connection_mode.getInt()){
        case slapcmZigZag:scfg.pillar_connection_mode=sla::PillarConnectionMode::zigzag;break;
        case slapcmCross:scfg.pillar_connection_mode=sla::PillarConnectionMode::cross;break;
        case slapcmDynamic:scfg.pillar_connection_mode=sla::PillarConnectionMode::dynamic;break;
        }
        scfg.ground_facing_only=c.branchingsupport_buildplate_only.getBool();
        scfg.pillar_widening_factor=c.branchingsupport_pillar_widening_factor.getFloat();
        scfg.base_radius_mm=.5*c.branchingsupport_base_diameter.getFloat();
        scfg.base_height_mm=c.branchingsupport_base_height.getFloat();
        scfg.pillar_base_safety_distance_mm=c.branchingsupport_base_safety_distance.getFloat()<EPSILON?
            scfg.safety_distance_mm:c.branchingsupport_base_safety_distance.getFloat();
        scfg.max_bridges_on_pillar=unsigned(c.branchingsupport_max_bridges_on_pillar.getInt());
        scfg.max_weight_on_model_support=c.branchingsupport_max_weight_on_model.getFloat();
    }
    return scfg;
}

sla::PadConfig::EmbedObject builtin_pad_cfg(const SLAPrintObjectConfig& c)
{
    sla::PadConfig::EmbedObject ret;

    ret.enabled = is_zero_elevation(c);

    if(ret.enabled) {
        ret.everywhere           = c.pad_around_object_everywhere.getBool();
        ret.object_gap_mm        = c.pad_object_gap.getFloat();
        ret.stick_width_mm       = c.pad_object_connector_width.getFloat();
        ret.stick_stride_mm      = c.pad_object_connector_stride.getFloat();
        ret.stick_penetration_mm = c.pad_object_connector_penetration
                                       .getFloat();
    }

    return ret;
}

sla::PadConfig make_pad_cfg(const SLAPrintObjectConfig& c)
{
    sla::PadConfig pcfg;

    pcfg.wall_thickness_mm = c.pad_wall_thickness.getFloat();
    pcfg.wall_slope = c.pad_wall_slope.getFloat() * PI / 180.0;

    pcfg.max_merge_dist_mm = c.pad_max_merge_distance.getFloat();
    pcfg.wall_height_mm = c.pad_wall_height.getFloat();
    pcfg.brim_size_mm = c.pad_brim_size.getFloat();

    // set builtin pad implicitly ON
    pcfg.embed_object = builtin_pad_cfg(c);

    return pcfg;
}

bool validate_pad(const indexed_triangle_set &pad, const sla::PadConfig &pcfg)
{
    // An empty pad can only be created if embed_object mode is enabled
    // and the pad is not forced everywhere
    return !pad.empty() || (pcfg.embed_object.enabled && !pcfg.embed_object.everywhere);
}

void SLAPrint::clear()
{
    std::scoped_lock<std::mutex> lock(this->state_mutex());
    // The following call should stop background processing if it is running.
    this->invalidate_all_steps();
    for (SLAPrintObject *object : m_objects)
        delete object;
    m_objects.clear();
    m_printer_input.clear();
    m_model.clear_objects();
}

// Transformation without rotation around Z and without a shift by X and Y.
Transform3d SLAPrint::sla_trafo(const ModelObject &model_object) const
{

    Vec3d corr = this->relative_correction();

    ModelInstance &model_instance = *model_object.instances.front();
    Vec3d          offset         = model_instance.get_offset();
    Vec3d          rotation       = model_instance.get_rotation();
    offset(0) = 0.;
    offset(1) = 0.;
    rotation(2) = 0.;

    offset.z() *= corr.z();

    auto trafo = Transform3d::Identity();
    trafo.translate(offset);
    trafo.scale(corr);
    trafo.rotate(Eigen::AngleAxisd(rotation.z(), Vec3d::UnitZ()));
    trafo.rotate(Eigen::AngleAxisd(rotation.y(), Vec3d::UnitY()));
    trafo.rotate(Eigen::AngleAxisd(rotation.x(), Vec3d::UnitX()));
    trafo.scale(model_instance.get_scaling_factor());
    trafo.scale(model_instance.get_mirror());

    if (model_instance.is_left_handed())
        trafo = Eigen::Scaling(Vec3d(-1., 1., 1.)) * trafo;

    return trafo;
}

// List of instances, where the ModelInstance transformation is a composite of sla_trafo and the transformation defined by SLAPrintObject::Instance.
static std::vector<SLAPrintObject::Instance> sla_instances(const ModelObject &model_object)
{
    std::vector<SLAPrintObject::Instance> instances;
    assert(! model_object.instances.empty());
    if (! model_object.instances.empty()) {
        Vec3d rotation0 = model_object.instances.front()->get_rotation();
        rotation0(2) = 0.;
        for (ModelInstance *model_instance : model_object.instances)
            if (model_instance->is_printable()) {
                instances.emplace_back(
                    model_instance->id(),
                    Point::new_scale(model_instance->get_offset(X), model_instance->get_offset(Y)),
                    float(Geometry::rotation_diff_z(rotation0, model_instance->get_rotation())));
            }
    }
    return instances;
}

std::vector<ObjectID> SLAPrint::print_object_ids() const
{
    std::vector<ObjectID> out;
    // Reserve one more for the caller to append the ID of the Print itself.
    out.reserve(m_objects.size() + 1);
    for (const SLAPrintObject *print_object : m_objects)
        out.emplace_back(print_object->id());
    return out;
}

bool SLAPrint::set_plate_context(const Point& origin,std::optional<std::vector<ObjectID>> instance_ids)
{
    if(instance_ids) {
        std::sort(instance_ids->begin(),instance_ids->end());
        instance_ids->erase(std::unique(instance_ids->begin(),instance_ids->end()),instance_ids->end());
    }
    std::scoped_lock<std::mutex> lock(this->state_mutex());
    if(m_plate_origin==origin && m_plate_instance_ids==instance_ids)return false;
    // Changing plate invalidates the merged layers and raster of the old
    // plate before any caller can export them. Native model IDs and original
    // world-space instance transforms are not mutated.
    invalidate_step(slapsMergeSlicesAndEval);
    if(m_plate_origin!=origin)for(SLAPrintObject* object:m_objects)if(sla_branching_tree_selected(object->config()))object->invalidate_step(slaposSupportTree);
    m_plate_origin=origin;
    m_plate_instance_ids=std::move(instance_ids);
    return true;
}

SLAPrint::ApplyStatus SLAPrint::apply(const Model &model, DynamicPrintConfig config, bool extruder_applied)
{
#ifdef _DEBUG
    check_model_ids_validity(model);
#endif /* _DEBUG */

    // Normalize the config.
    config.option("sla_print_settings_id",        true);
    config.option("sla_material_settings_id",     true);
    config.option("printer_settings_id",          true);
    // Collect changes to print config.
    t_config_option_keys print_diff    = m_print_config.diff(config);
    t_config_option_keys printer_diff  = m_printer_config.diff(config);
    t_config_option_keys material_diff = m_material_config.diff(config);
    t_config_option_keys object_diff   = m_default_object_config.diff(config);
    t_config_option_keys placeholder_parser_diff = m_placeholder_parser.config_diff(config);
    const bool official_changed=(!sla::official_timing_model(full_print_config()).empty()||!sla::official_timing_model(config).empty())&&
        std::any_of(placeholder_parser_diff.begin(),placeholder_parser_diff.end(),[](const std::string& key){return sla::is_official_timing_key(key);});

    // Do not use the ApplyStatus as we will use the max function when updating apply_status.
    unsigned int apply_status = APPLY_STATUS_UNCHANGED;
    auto update_apply_status = [&apply_status](bool invalidated)
        { apply_status = std::max<unsigned int>(apply_status, invalidated ? APPLY_STATUS_INVALIDATED : APPLY_STATUS_CHANGED); };
    if (! (print_diff.empty() && printer_diff.empty() && material_diff.empty() && object_diff.empty()))
        update_apply_status(false);

    // Grab the lock for the Print / PrintObject milestones.
    std::scoped_lock<std::mutex> lock(this->state_mutex());

    // The following call may stop the background processing.
    bool invalidate_all_model_objects = false;
    if (! print_diff.empty())
        update_apply_status(this->invalidate_state_by_config_options(print_diff, invalidate_all_model_objects));
    if (! printer_diff.empty())
        update_apply_status(this->invalidate_state_by_config_options(printer_diff, invalidate_all_model_objects));
    if (! material_diff.empty())
        update_apply_status(this->invalidate_state_by_config_options(material_diff, invalidate_all_model_objects));
    if(official_changed)update_apply_status(this->invalidate_step(slapsMergeSlicesAndEval));

    // Apply variables to placeholder parser. The placeholder parser is currently used
    // only to generate the output file name.
    if (! placeholder_parser_diff.empty()) {
        // update_apply_status(this->invalidate_step(slapsRasterize));
        m_placeholder_parser.apply_config(config);
        // Set the profile aliases for the PrintBase::output_filename()
        m_placeholder_parser.set("print_preset",            config.option("sla_print_settings_id")->clone());
        m_placeholder_parser.set("material_preset",         config.option("sla_material_settings_id")->clone());
        m_placeholder_parser.set("printer_preset",          config.option("printer_settings_id")->clone());
    }

    // It is also safe to change m_config now after this->invalidate_state_by_config_options() call.
    m_print_config.apply_only(config, print_diff, true);
    m_printer_config.apply_only(config, printer_diff, true);
    // Handle changes to material config.
    m_material_config.apply_only(config, material_diff, true);
    // Handle changes to object config defaults
    m_default_object_config.apply_only(config, object_diff, true);

    if (m_printer) m_printer->apply(m_printer_config);

    struct ModelObjectStatus {
        enum Status {
            Unknown,
            Old,
            New,
            Moved,
            Deleted,
        };
        ModelObjectStatus(ObjectID id, Status status = Unknown) : id(id), status(status) {}
        ObjectID                id;
        Status                  status;
        // Search by id.
        bool operator<(const ModelObjectStatus &rhs) const { return id < rhs.id; }
    };
    std::set<ModelObjectStatus> model_object_status;

    // 1) Synchronize model objects.
    if (model.id() != m_model.id() || invalidate_all_model_objects) {
        // Kill everything, initialize from scratch.
        // Stop background processing.
        this->call_cancel_callback();
        update_apply_status(this->invalidate_all_steps());
        for (SLAPrintObject *object : m_objects) {
            model_object_status.emplace(object->model_object()->id(), ModelObjectStatus::Deleted);
            update_apply_status(object->invalidate_all_steps());
            delete object;
        }
        m_objects.clear();
        m_model.assign_copy(model);
        for (const ModelObject *model_object : m_model.objects)
            model_object_status.emplace(model_object->id(), ModelObjectStatus::New);
    } else {
        if (model_object_list_equal(m_model, model)) {
            // The object list did not change.
            for (const ModelObject *model_object : m_model.objects)
                model_object_status.emplace(model_object->id(), ModelObjectStatus::Old);
        } else if (model_object_list_extended(m_model, model)) {
            // Add new objects. Their volumes and configs will be synchronized later.
            update_apply_status(this->invalidate_step(slapsMergeSlicesAndEval));
            for (const ModelObject *model_object : m_model.objects)
                model_object_status.emplace(model_object->id(), ModelObjectStatus::Old);
            for (size_t i = m_model.objects.size(); i < model.objects.size(); ++ i) {
                model_object_status.emplace(model.objects[i]->id(), ModelObjectStatus::New);
                m_model.objects.emplace_back(ModelObject::new_copy(*model.objects[i]));
                m_model.objects.back()->set_model(&m_model);
            }
        } else {
            // Reorder the objects, add new objects.
            // First stop background processing before shuffling or deleting the PrintObjects in the object list.
            this->call_cancel_callback();
            update_apply_status(this->invalidate_step(slapsMergeSlicesAndEval));
            // Second create a new list of objects.
            std::vector<ModelObject*> model_objects_old(std::move(m_model.objects));
            m_model.objects.clear();
            m_model.objects.reserve(model.objects.size());
            auto by_id_lower = [](const ModelObject *lhs, const ModelObject *rhs){ return lhs->id() < rhs->id(); };
            std::sort(model_objects_old.begin(), model_objects_old.end(), by_id_lower);
            for (const ModelObject *mobj : model.objects) {
                auto it = std::lower_bound(model_objects_old.begin(), model_objects_old.end(), mobj, by_id_lower);
                if (it == model_objects_old.end() || (*it)->id() != mobj->id()) {
                    // New ModelObject added.
                    m_model.objects.emplace_back(ModelObject::new_copy(*mobj));
                    m_model.objects.back()->set_model(&m_model);
                    model_object_status.emplace(mobj->id(), ModelObjectStatus::New);
                } else {
                    // Existing ModelObject re-added (possibly moved in the list).
                    m_model.objects.emplace_back(*it);
                    model_object_status.emplace(mobj->id(), ModelObjectStatus::Moved);
                }
            }
            bool deleted_any = false;
            for (ModelObject *&model_object : model_objects_old) {
                if (model_object_status.find(ModelObjectStatus(model_object->id())) == model_object_status.end()) {
                    model_object_status.emplace(model_object->id(), ModelObjectStatus::Deleted);
                    deleted_any = true;
                } else
                    // Do not delete this ModelObject instance.
                    model_object = nullptr;
            }
            if (deleted_any) {
                // Delete PrintObjects of the deleted ModelObjects.
                std::vector<SLAPrintObject*> print_objects_old = std::move(m_objects);
                m_objects.clear();
                m_objects.reserve(print_objects_old.size());
                for (SLAPrintObject *print_object : print_objects_old) {
                    auto it_status = model_object_status.find(ModelObjectStatus(print_object->model_object()->id()));
                    assert(it_status != model_object_status.end());
                    if (it_status->status == ModelObjectStatus::Deleted) {
                        update_apply_status(print_object->invalidate_all_steps());
                        delete print_object;
                    } else
                        m_objects.emplace_back(print_object);
                }
                for (ModelObject *model_object : model_objects_old)
                    delete model_object;
            }
        }
    }

    // 2) Map print objects including their transformation matrices.
    struct PrintObjectStatus {
        enum Status {
            Unknown,
            Deleted,
            Reused,
            New
        };
        PrintObjectStatus(SLAPrintObject *print_object, Status status = Unknown) :
            id(print_object->model_object()->id()),
            print_object(print_object),
            trafo(print_object->trafo()),
            status(status) {}
        PrintObjectStatus(ObjectID id) : id(id), print_object(nullptr), trafo(Transform3d::Identity()), status(Unknown) {}
        // ID of the ModelObject & PrintObject
        ObjectID         id;
        // Pointer to the old PrintObject
        SLAPrintObject  *print_object;
        // Trafo generated with model_object->world_matrix(true)
        Transform3d      trafo;
        Status           status;
        // Search by id.
        bool operator<(const PrintObjectStatus &rhs) const { return id < rhs.id; }
    };
    std::multiset<PrintObjectStatus> print_object_status;
    for (SLAPrintObject *print_object : m_objects)
        print_object_status.emplace(PrintObjectStatus(print_object));

    // 3) Synchronize ModelObjects & PrintObjects.
    std::vector<SLAPrintObject*> print_objects_new;
    print_objects_new.reserve(std::max(m_objects.size(), m_model.objects.size()));
    bool new_objects = false;
    for (size_t idx_model_object = 0; idx_model_object < model.objects.size(); ++ idx_model_object) {
        ModelObject &model_object = *m_model.objects[idx_model_object];
        auto it_status = model_object_status.find(ModelObjectStatus(model_object.id()));
        assert(it_status != model_object_status.end());
        assert(it_status->status != ModelObjectStatus::Deleted);
        // PrintObject for this ModelObject, if it exists.
        auto it_print_object_status = print_object_status.end();
        if (it_status->status != ModelObjectStatus::New) {
            // Update the ModelObject instance, possibly invalidate the linked PrintObjects.
            assert(it_status->status == ModelObjectStatus::Old || it_status->status == ModelObjectStatus::Moved);
            const ModelObject &model_object_new       = *model.objects[idx_model_object];
            // Geometry associations are plate-global. An identity changed
            // on an object outside this active plate can make a previously
            // unique target ambiguous; invalidate final exposure as well.
            auto association_value=[](const ModelObject& object,const char* name){
                const auto* option=object.config.get().option<ConfigOptionString>(name);
                return option?option->value:std::string{};
            };
            if(association_value(model_object,"support_cross_mini_identity")!=association_value(model_object_new,"support_cross_mini_identity")||
               association_value(model_object,"support_cross_mini_links")!=association_value(model_object_new,"support_cross_mini_links"))
                update_apply_status(this->invalidate_step(slapsMergeSlicesAndEval));
            it_print_object_status = print_object_status.lower_bound(PrintObjectStatus(model_object.id()));
            if (it_print_object_status != print_object_status.end() && it_print_object_status->id != model_object.id())
                it_print_object_status = print_object_status.end();
            // Check whether a model part volume was added or removed, their transformations or order changed.
            bool model_parts_differ = model_volume_list_changed(model_object, model_object_new, ModelVolumeType::MODEL_PART);
            const bool support_regions_differ=model_volume_list_changed(model_object,model_object_new,ModelVolumeType::SUPPORT_BLOCKER)||
                model_volume_list_changed(model_object,model_object_new,ModelVolumeType::SUPPORT_ENFORCER);
            bool sla_trafo_differs  =
                model_object.instances.empty() != model_object_new.instances.empty() ||
                (! model_object.instances.empty() &&
                  (! sla_trafo(model_object).isApprox(sla_trafo(model_object_new)) ||
                    model_object.instances.front()->is_left_handed() != model_object_new.instances.front()->is_left_handed()));
            if (model_parts_differ || sla_trafo_differs || support_regions_differ) {
                // The very first step (the slicing step) is invalidated. One may freely remove all associated PrintObjects.
                if (it_print_object_status != print_object_status.end()) {
                    update_apply_status(it_print_object_status->print_object->invalidate_all_steps());
                    const_cast<PrintObjectStatus&>(*it_print_object_status).status = PrintObjectStatus::Deleted;
                }
                // Copy content of the ModelObject including its ID, do not change the parent.
                model_object.assign_copy(model_object_new);
            } else {
                // Synchronize Object's config.
                bool object_config_changed = ! model_object.config.timestamp_matches(model_object_new.config);
                if (object_config_changed)
                    model_object.config.assign_config(model_object_new.config);
                if (! object_diff.empty() || object_config_changed) {
                    SLAPrintObjectConfig new_config = m_default_object_config;
                    new_config.apply(model_object.config.get(), true);
                    if (it_print_object_status != print_object_status.end()) {
                        t_config_option_keys diff = it_print_object_status->print_object->config().diff(new_config);
                        if (! diff.empty()) {
                            update_apply_status(it_print_object_status->print_object->invalidate_state_by_config_options(diff));
                            it_print_object_status->print_object->config_apply_only(new_config, diff, true);
                        }
                    }
                }

                bool old_user_modified = model_object.sla_points_status == sla::PointsStatus::UserModified;
                bool new_user_modified = model_object_new.sla_points_status == sla::PointsStatus::UserModified;
                if ((old_user_modified && ! new_user_modified) || // switching to automatic supports from manual supports
                    (! old_user_modified && new_user_modified) || // switching to manual supports from automatic supports
                    (new_user_modified && model_object.sla_support_points != model_object_new.sla_support_points)) {
                    if (it_print_object_status != print_object_status.end())
                        update_apply_status(it_print_object_status->print_object->invalidate_step(slaposSupportPoints));

                    model_object.sla_support_points = model_object_new.sla_support_points;
                }
                model_object.sla_points_status = model_object_new.sla_points_status;

                // Invalidate hollowing if drain holes have changed
                if (model_object.sla_drain_holes != model_object_new.sla_drain_holes)
                {
                    model_object.sla_drain_holes = model_object_new.sla_drain_holes;
                    if (it_print_object_status != print_object_status.end())
                        update_apply_status(it_print_object_status->print_object->invalidate_step(slaposDrillHoles));
                }

                // Copy the ModelObject name, input_file and instances. The instances will compared against PrintObject instances in the next step.
                model_object.name       = model_object_new.name;
                model_object.input_file = model_object_new.input_file;
                model_object.clear_instances();
                model_object.instances.reserve(model_object_new.instances.size());
                for (const ModelInstance *model_instance : model_object_new.instances) {
                    model_object.instances.emplace_back(new ModelInstance(*model_instance));
                    model_object.instances.back()->set_model_object(&model_object);
                }
            }
        }

        std::vector<SLAPrintObject::Instance> new_instances = sla_instances(model_object);
        if(m_plate_instance_ids) {
            const auto& ids=*m_plate_instance_ids;
            new_instances.erase(std::remove_if(new_instances.begin(),new_instances.end(),[&](const auto& instance) {
                return !std::binary_search(ids.begin(),ids.end(),instance.instance_id);
            }),new_instances.end());
        }
        if (it_print_object_status != print_object_status.end() && it_print_object_status->status != PrintObjectStatus::Deleted) {
            // The SLAPrintObject is already there.
            if (new_instances.empty()) {
                const_cast<PrintObjectStatus&>(*it_print_object_status).status = PrintObjectStatus::Deleted;
            } else {
                if (new_instances != it_print_object_status->print_object->instances()) {
                    // Instances changed.
                    it_print_object_status->print_object->set_instances(new_instances);
                    if(sla_branching_tree_selected(it_print_object_status->print_object->config()))
                        update_apply_status(it_print_object_status->print_object->invalidate_step(slaposSupportTree));
                    update_apply_status(this->invalidate_step(slapsMergeSlicesAndEval));
                }
                print_objects_new.emplace_back(it_print_object_status->print_object);
                const_cast<PrintObjectStatus&>(*it_print_object_status).status = PrintObjectStatus::Reused;
            }
        } else if (! new_instances.empty()) {
            auto print_object = new SLAPrintObject(this, &model_object);

            // FIXME: this invalidates the transformed mesh in SLAPrintObject
            // which is expensive to calculate (especially the raw_mesh() call)
            print_object->set_trafo(sla_trafo(model_object), model_object.instances.front()->is_left_handed());

            print_object->set_instances(std::move(new_instances));

            print_object->config_apply(m_default_object_config, true);
            print_object->config_apply(model_object.config.get(), true);
            print_objects_new.emplace_back(print_object);
            new_objects = true;
        }
    }

    if (m_objects != print_objects_new) {
        this->call_cancel_callback();
        update_apply_status(this->invalidate_all_steps());
        m_objects = print_objects_new;
        // Delete the PrintObjects marked as Unknown or Deleted.
        for (auto &pos : print_object_status)
            if (pos.status == PrintObjectStatus::Unknown || pos.status == PrintObjectStatus::Deleted) {
                update_apply_status(pos.print_object->invalidate_all_steps());
                delete pos.print_object;
            }
        if (new_objects)
            update_apply_status(false);
    }

    if(m_objects.empty()) {
        m_printer_input = {};
        m_print_statistics = {};
    }

#ifdef _DEBUG
    check_model_ids_equal(m_model, model);
#endif /* _DEBUG */

    m_full_print_config = std::move(config);
    return static_cast<ApplyStatus>(apply_status);
}

// After calling the apply() function, set_task() may be called to limit the task to be processed by process().
void SLAPrint::set_task(const TaskParams &params)
{
    // Grab the lock for the Print / PrintObject milestones.
    std::scoped_lock<std::mutex> lock(this->state_mutex());

    int n_object_steps = int(params.to_object_step) + 1;
    if (n_object_steps == 0)
        n_object_steps = int(slaposCount);

    if (params.single_model_object.valid()) {
        // Find the print object to be processed with priority.
        SLAPrintObject *print_object = nullptr;
        size_t          idx_print_object = 0;
        for (; idx_print_object < m_objects.size(); ++ idx_print_object)
            if (m_objects[idx_print_object]->model_object()->id() == params.single_model_object) {
                print_object = m_objects[idx_print_object];
                break;
            }
        assert(print_object != nullptr);
        // Find out whether the priority print object is being currently processed.
        bool running = false;
        for (int istep = 0; istep < n_object_steps; ++ istep) {
            if (! print_object->m_stepmask[size_t(istep)])
                // Step was skipped, cancel.
                break;
            if (print_object->is_step_started_unguarded(SLAPrintObjectStep(istep))) {
                // No step was skipped, and a wanted step is being processed. Don't cancel.
                running = true;
                break;
            }
        }
        if (! running)
            this->call_cancel_callback();

        // Now the background process is either stopped, or it is inside one of the print object steps to be calculated anyway.
        if (params.single_model_instance_only) {
            // Suppress all the steps of other instances.
            for (SLAPrintObject *po : m_objects)
                for (size_t istep = 0; istep < slaposCount; ++ istep)
                    po->m_stepmask[istep] = false;
        } else if (! running) {
            // Swap the print objects, so that the selected print_object is first in the row.
            // At this point the background processing must be stopped, so it is safe to shuffle print objects.
            if (idx_print_object != 0)
                std::swap(m_objects.front(), m_objects[idx_print_object]);
        }
        // and set the steps for the current object.
        for (int istep = 0; istep < n_object_steps; ++ istep)
            print_object->m_stepmask[size_t(istep)] = true;
        for (int istep = n_object_steps; istep < int(slaposCount); ++ istep)
            print_object->m_stepmask[size_t(istep)] = false;
    } else {
        // Slicing all objects.
        bool running = false;
        for (SLAPrintObject *print_object : m_objects)
            for (int istep = 0; istep < n_object_steps; ++ istep) {
                if (! print_object->m_stepmask[size_t(istep)]) {
                    // Step may have been skipped. Restart.
                    goto loop_end;
                }
                if (print_object->is_step_started_unguarded(SLAPrintObjectStep(istep))) {
                    // This step is running, and the state cannot be changed due to the this->state_mutex() being locked.
                    // It is safe to manipulate m_stepmask of other SLAPrintObjects and SLAPrint now.
                    running = true;
                    goto loop_end;
                }
            }
    loop_end:
        if (! running)
            this->call_cancel_callback();
        for (SLAPrintObject *po : m_objects) {
            for (int istep = 0; istep < n_object_steps; ++ istep)
                po->m_stepmask[size_t(istep)] = true;
            for (auto istep = size_t(n_object_steps); istep < slaposCount; ++ istep)
                po->m_stepmask[istep] = false;
        }
    }

    // Each new task replaces the previous task's print-step mask. An export
    // can supersede a support-only preview before finalize() has reset it.
    const size_t print_steps = params.to_object_step != -1 ? 0 :
        (params.to_print_step != -1 ? size_t(params.to_print_step) + 1 : m_stepmask.size());
    for (size_t step = 0; step < m_stepmask.size(); ++step)
        m_stepmask[step] = step < print_steps;
}

// Clean up after process() finished, either with success, error or if canceled.
// The adjustments on the SLAPrint / SLAPrintObject data due to set_task() are to be reverted here.
void SLAPrint::finalize()
{
    for (SLAPrintObject *po : m_objects)
        for (size_t istep = 0; istep < slaposCount; ++ istep)
            po->m_stepmask[istep] = true;
    for (size_t istep = 0; istep < slapsCount; ++ istep)
        m_stepmask[istep] = true;
}

// Generate a recommended output file name based on the format template, default extension, and template parameters
// (timestamps, object placeholders derived from the model, current placeholder prameters and print statistics.
// Use the final print statistics if available, or just keep the print statistics placeholders if not available yet (before the output is finalized).
std::string SLAPrint::output_filename(const std::string &filename_base) const
{
    DynamicConfig config = this->finished() ? this->print_statistics().config() : this->print_statistics().placeholders();
    const std::string ext=m_printer_config.sla_archive_format.value=="SL1SVG"?".sl1_svg":".sl1";
    // The shared filename_format definition defaults to an FDM-only
    // filament/initial-tool template. SLA has neither placeholder.
    // Keep user-defined SLA templates (and their explicit error reporting),
    // but replace exactly the inherited FDM default with the native base.
    const std::string& configured=m_print_config.filename_format.value;
    const std::string format=configured=="{input_filename_base}_{filament_type[initial_tool]}_{print_time}.gcode"?
        "{input_filename_base}":configured;
    auto name=this->PrintBase::output_filename(format, ext, filename_base, &config);
    if(ext==".sl1_svg")return boost::filesystem::path(name).replace_extension(ext).string();
    return name;
}

StringObjectException SLAPrint::validate(std::vector<StringObjectException> *warnings, Polygons *collison_polygons, std::vector<std::pair<Polygon, float>> *height_polygons) const
{
    for(SLAPrintObject * po : m_objects) {

        const ModelObject *mo = po->model_object();
        bool supports_en = po->config().supports_enable.getBool();

        sla::SupportTreeConfig cfg = make_support_cfg(po->config());
        if(supports_en&&!cfg.mini_support_metadata_valid)
            return {L("Invalid saved miniature supports. Clear or repair their settings."),po};
        if(supports_en&&!cfg.head_width_metadata_valid)
            return {L("Invalid saved native head width metadata. Clear or repair the individual settings."),po};

        if(supports_en &&
           mo->sla_points_status == sla::PointsStatus::UserModified &&
           mo->sla_support_points.empty() && cfg.manual_mini_supports.empty())
            return {L("Cannot proceed without support points! "
                     "Add support points or disable support generation."), po};

        double elv = cfg.object_elevation_mm;

        sla::PadConfig padcfg = make_pad_cfg(po->config());
        sla::PadConfig::EmbedObject &builtinpad = padcfg.embed_object;

        if(supports_en && !builtinpad.enabled && elv < cfg.head_fullwidth())
            return {L(
                "Elevation is too low for object. Use the \"Pad around "
                "object\" feature to print the object without elevation."), po};

        if(supports_en && builtinpad.enabled &&
           cfg.pillar_base_safety_distance_mm < builtinpad.object_gap_mm) {
            return {L(
                "The endings of the support pillars will be deployed on the "
                "gap between the object and the pad. 'Support base safety "
                "distance' has to be greater than the 'Pad object gap' "
                "parameter to avoid this."), po};
        }

        std::string pval = padcfg.validate();
        if (!pval.empty()) return {pval, po};
    }

    try {
        const auto official=sla::official_sla_cycle_profile(full_print_config());
        if(official&&official->dynamic&&warnings)
            warnings->push_back({L("Dynamic SLA sensor feedback is not predicted; cycle estimates use fixed profile values.")});
    } catch(const std::exception& e){return {e.what()};}
    if (m_printer_config.sla_archive_format.value!="SL1"&&m_printer_config.sla_archive_format.value!="SL1SVG")
        return {L("Unsupported SLA exposure archive format.")};
    if(m_printer_config.sla_archive_format.value=="SL1SVG"&&(!std::isfinite(m_printer_config.sla_output_precision.value)||m_printer_config.sla_output_precision.value<0.000001||m_printer_config.sla_output_precision.value>1.))
        return {L("Invalid SVG exposure coordinate precision.")};
    for (const double time : {m_printer_config.fast_tilt_time.value, m_printer_config.slow_tilt_time.value, m_printer_config.high_viscosity_tilt_time.value})
        if (!std::isfinite(time) || time < 0.) return {L("Invalid SLA tilt duration estimate.")};
    if (!std::isfinite(m_printer_config.area_fill.value) || m_printer_config.area_fill.value < 0. || m_printer_config.area_fill.value > 100.)
        return {L("Invalid SLA tilt area threshold.")};

    if (m_material_config.zcorrection_layers.getInt() < 0)
        return {L("Z exposure compensation layers cannot be negative.")};

    double expt_max = m_printer_config.max_exposure_time.getFloat();
    double expt_min = m_printer_config.min_exposure_time.getFloat();
    double expt_cur = m_material_config.exposure_time.getFloat();

    if (expt_cur < expt_min || expt_cur > expt_max)
        return {L("Exposition time is out of printer profile bounds.")};

    double iexpt_max = m_printer_config.max_initial_exposure_time.getFloat();
    double iexpt_min = m_printer_config.min_initial_exposure_time.getFloat();
    double iexpt_cur = m_material_config.initial_exposure_time.getFloat();

    if (iexpt_cur < iexpt_min || iexpt_cur > iexpt_max)
        return {L("Initial exposition time is out of printer profile bounds.")};

    return {};
}

std::vector<double> SLAPrint::exposure_layer_heights() const
{
    if (!finished() || !m_printer || !m_printer->has_complete_layers(m_printer_input.size()))
        return {};
    std::vector<double> heights;
    heights.reserve(m_printer_input.size());
    for (const auto &layer : m_printer_input) {
        // The merged level is the bed-relative top of the actual printed
        // layer. Subtract half its thickness for the corresponding section.
        if (layer.slices().empty()) return {};
        heights.push_back(unscaled<double>(layer.level()) -
                          0.5 * layer.slices().front().get().layer_height());
    }
    return heights;
}

sla::EncodedRaster SLAPrint::exposure_layer(size_t index) const
{
    if (!finished() || !m_printer || index >= m_printer_input.size() ||
        !m_printer->has_complete_layers(m_printer_input.size()))
        return {};
    return m_printer->layer_copy(index);
}

bool SLAPrint::exposure_stack_ready() const
{
    return finished() && m_printer && m_printer->has_complete_layers(m_printer_input.size());
}

size_t SLAPrint::cross_mini_geometry_stamp() const
{
    return exposure_stack_ready()?step_state_with_timestamp(slapsRasterize).timestamp:0;
}

std::vector<SLAIslandRegion> find_sla_layer_islands(const ExPolygons &section,
    const ExPolygons &below, double min_area_mm2, ExPolygons *geometry)
{
    if (!std::isfinite(min_area_mm2) || min_area_mm2 < 0.)
        throw SlicingError("Invalid SLA island area threshold.");
    std::vector<SLAIslandRegion> result;
    if (geometry) geometry->clear();
    // Cull the vast majority of support tips before invoking the exact
    // polygon intersection; do not compare contour vertices alone.
    std::vector<std::pair<BoundingBox, size_t>> candidates;
    candidates.reserve(below.size());
    for (size_t j = 0; j < below.size(); ++j)
        if (!below[j].contour.points.empty())
            candidates.emplace_back(below[j].contour.bounding_box(), j);
    std::sort(candidates.begin(), candidates.end(), [](const auto &a, const auto &b) {
        return a.first.min.x() < b.first.min.x();
    });
    const double area_scale = SCALING_FACTOR * SCALING_FACTOR;
    for (const ExPolygon &region : section) {
        if (region.contour.points.empty()) continue;
        const double area = region.area() * area_scale;
        if (area <= 0. || area < min_area_mm2) continue;
        const BoundingBox bounds = region.contour.bounding_box();
        bool connected = false;
        for (const auto &candidate : candidates) {
            if (candidate.first.min.x() > bounds.max.x()) break;
            if (!bounds.overlap(candidate.first)) continue;
            const ExPolygons overlap = intersection_ex(region, below[candidate.second]);
            if (std::any_of(overlap.begin(), overlap.end(),
                            [](const ExPolygon &p) { return p.area() > 0.; })) {
                connected = true;
                break;
            }
        }
        if (!connected) {
            const Point center = bounds.center();
            result.push_back({area, unscaled<double>(center.x()), unscaled<double>(center.y())});
            if (geometry) geometry->push_back(region);
        }
    }
    return result;
}

std::vector<SLALayerContactRegion> sla_layer_contact_coverage(const ExPolygons& section,const ExPolygons& below,
    double min_area_mm2,size_t& work,size_t budget,ExPolygons* reviewed_geometry)
{
    if(reviewed_geometry)reviewed_geometry->clear();
    if(!std::isfinite(min_area_mm2)||min_area_mm2<0.||work>budget)
        throw SlicingError(L("Invalid layer contact analysis parameters."));
    auto consume=[&](size_t n){
        if(n>budget-work)throw SlicingError(L("Layer contact analysis exceeds its work limit."));
        work+=n;
    };
    auto count=[&](const ExPolygon& p){
        consume(p.contour.size());for(const auto& h:p.holes)consume(h.size());
    };
    consume(below.size());consume(section.size());
    std::vector<std::pair<BoundingBox,size_t>> candidates;candidates.reserve(below.size());
    for(size_t i=0;i<below.size();++i){
        count(below[i]);if(!below[i].contour.points.empty())candidates.emplace_back(below[i].contour.bounding_box(),i);
    }
    std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.first.min.x()<b.first.min.x();});
    std::vector<SLALayerContactRegion> result;result.reserve(section.size());
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    for(const auto& region:section){
        count(region);
        const double area=region.area()*area_scale;
        if(!std::isfinite(area))throw SlicingError(L("Invalid layer contact analysis geometry."));
        if(region.contour.points.empty()||area<=0.||area<min_area_mm2)continue;
        const BoundingBox bounds=region.contour.bounding_box();
        ExPolygons clips;
        for(const auto& candidate:candidates){
            consume(1);
            if(candidate.first.min.x()>bounds.max.x())break;
            if(!bounds.overlap(candidate.first))continue;
            count(below[candidate.second]);
            clips.push_back(below[candidate.second]);
        }
        double covered=0.;
        if(!clips.empty()){
            // Union the preceding regions before intersecting, even for
            // caller-supplied overlapping input: never double count contact.
            auto merged=union_ex(clips);for(const auto& p:merged)count(p);
            const auto overlap=intersection_ex(region,merged);
            for(const auto& p:overlap){count(p);covered+=std::max(0.,p.area()*area_scale);}
        }
        if(!std::isfinite(covered)||covered>area+std::max(1e-7,area*1e-6))
            throw SlicingError(L("Invalid layer contact analysis geometry."));
        const Point center=bounds.center();
        result.push_back({area,std::clamp(covered,0.,area),unscaled<double>(center.x()),unscaled<double>(center.y())});
        if(reviewed_geometry)reviewed_geometry->push_back(region);
    }
    return result;
}
SLALayerContactReport SLAPrint::layer_contact_report(double minimum_ratio,double min_area_mm2) const
{
    if(!std::isfinite(minimum_ratio)||minimum_ratio<=0.||minimum_ratio>1.||
       !std::isfinite(min_area_mm2)||min_area_mm2<0.)
        throw SlicingError(L("Invalid layer contact analysis parameters."));
    if(!exposure_stack_ready())
        throw SlicingError(L("SLA layer images are incomplete. Slice the entire plate before exporting."));
    SLALayerContactReport report;size_t work=0;
    if(m_printer_input.size()>20000)throw SlicingError(L("Layer contact analysis exceeds its work limit."));
    const ExPolygons empty;
    for(size_t i=0;i<m_printer_input.size();++i){
        const auto& layer=m_printer_input[i];if(layer.slices().empty())continue;
        const double top=unscaled<double>(layer.level()),thickness=layer.slices().front().get().layer_height(),bottom=top-thickness;
        ++report.checked_layers;
        if(i==0&&bottom<=1e-5)continue;
        const bool contiguous=i>0&&std::abs(unscaled<double>(m_printer_input[i-1].level())-bottom)<=1e-5;
        const auto regions=sla_layer_contact_coverage(layer.transformed_slices(),contiguous?m_printer_input[i-1].transformed_slices():empty,min_area_mm2,work);
        bool affected=false;
        for(const auto& region:regions){
            ++report.checked_regions;
            const double ratio=region.covered_mm2/region.area_mm2;
            if(ratio<=0.){++report.disconnected_regions;continue;}
            if(ratio+1.e-10>=minimum_ratio)continue;
            ++report.weak_regions;affected=true;
            report.weak_uncovered_area_mm2+=region.area_mm2-region.covered_mm2;
            if(ratio<report.minimum_positive_ratio){report.minimum_positive_ratio=ratio;report.worst_layer=i+1;}
            if(report.findings.size()<200)report.findings.push_back({i,top-thickness*.5,region});
        }
        if(affected){++report.affected_layers;report.affected_layer_indices.push_back(i);}
    }
    return report;
}

ExPolygons SLAPrint::weak_contact_layer_polygons(size_t i,double minimum_ratio,double min_area_mm2) const
{
    if(!std::isfinite(minimum_ratio)||minimum_ratio<=0.||minimum_ratio>1.||
       !std::isfinite(min_area_mm2)||min_area_mm2<0.)
        throw SlicingError(L("Invalid layer contact analysis parameters."));
    if(!exposure_stack_ready()||i>=m_printer_input.size())return {};
    const auto& layer=m_printer_input[i];
    if(i==0||layer.slices().empty())return {};
    const double bottom=unscaled<double>(layer.level())-layer.slices().front().get().layer_height();
    if(std::abs(unscaled<double>(m_printer_input[i-1].level())-bottom)>1e-5)return {};
    const auto& below=m_printer_input[i-1].transformed_slices();
    size_t work=0,vertices=0;ExPolygons reviewed,weak;
    const auto regions=sla_layer_contact_coverage(layer.transformed_slices(),below,min_area_mm2,work,10000000,&reviewed);
    for(size_t j=0;j<regions.size();++j){
        const auto& r=regions[j];const double ratio=r.covered_mm2/r.area_mm2;
        if(ratio<=0.||ratio+1.e-10>=minimum_ratio)continue;
        // The orange overlay is the actual portion of a weakly connected
        // exposure region NOT covered by the preceding layer, not its box
        // or the entire component.
        auto count=[&](const ExPolygon& p){
            size_t n=p.contour.size();for(const auto& h:p.holes)n+=h.size();return n;
        };
        size_t n=count(reviewed[j]);if(n>10000000-work)throw SlicingError(L("Layer contact analysis exceeds its work limit."));work+=n;
        ExPolygons local_below;
        const auto bounds=reviewed[j].contour.bounding_box();
        for(const auto& p:below){
            if(work>=10000000)throw SlicingError(L("Layer contact analysis exceeds its work limit."));++work;
            if(p.contour.points.empty()||!bounds.overlap(p.contour.bounding_box()))continue;
            n=count(p);if(n>10000000-work)throw SlicingError(L("Layer contact analysis exceeds its work limit."));work+=n;
            local_below.push_back(p);
        }
        const auto pieces=diff_ex(reviewed[j],union_ex(local_below));
        for(const auto& piece:pieces){
            n=count(piece);if(n>100000-vertices)throw SlicingError(L("Weak contact overlay exceeds its display limit."));
            vertices+=n;weak.push_back(piece);
        }
    }
    return weak;
}

SLAIslandReport SLAPrint::island_report(double min_area_mm2) const
{
    if (!std::isfinite(min_area_mm2) || min_area_mm2 < 0.)
        throw SlicingError("Invalid SLA island area threshold.");
    if (!exposure_stack_ready())
        throw SlicingError(L("SLA layer images are incomplete. Slice the entire plate before exporting."));
    SLAIslandReport report;
    const ExPolygons empty;
    for (size_t i = 0; i < m_printer_input.size(); ++i) {
        const auto &layer = m_printer_input[i];
        if (layer.slices().empty()) continue;
        const double top = unscaled<double>(layer.level());
        const double thickness = layer.slices().front().get().layer_height();
        const double bottom = top - thickness;
        ++report.checked_layers;
        // The platform supports the first exposure only. A genuinely empty
        // intervening layer must not be bridged by comparing across the gap.
        if (i == 0 && bottom <= 1e-5) continue;
        const bool contiguous = i > 0 &&
            std::abs(unscaled<double>(m_printer_input[i-1].level()) - bottom) <= 1e-5;
        const auto regions = find_sla_layer_islands(layer.transformed_slices(),
            contiguous ? m_printer_input[i-1].transformed_slices() : empty, min_area_mm2);
        if (!regions.empty()) {
            ++report.affected_layers;
            report.affected_layer_indices.push_back(i);
        }
        report.disconnected_regions += regions.size();
        for (const auto &region : regions) {
            report.disconnected_area_mm2 += region.area_mm2;
            if (report.findings.size() < 100)
                report.findings.push_back({i, top - thickness * 0.5, region});
        }
    }
    return report;
}

static SLALaserVectorPlan plan_sla_laser_section_impl(const ExPolygons& section,double spacing_mm,double angle_degrees,bool concentric,size_t contour_passes,double contour_gap_mm,bool grid,double density_percent)
{
    if(!std::isfinite(density_percent)||density_percent<5.||density_percent>100.)
        throw SlicingError("Invalid geometric fill density.");
    if(concentric&&grid)throw SlicingError("Concentric and grid geometry are mutually exclusive.");
    if(contour_passes>10||!std::isfinite(contour_gap_mm)||contour_gap_mm<.01||contour_gap_mm>3.)
        throw SlicingError("Invalid geometric contour count or spacing.");
    if(!std::isfinite(spacing_mm)||spacing_mm<.005||spacing_mm>5.||
       !std::isfinite(angle_degrees)||angle_degrees<0.||angle_degrees>=180.)
        throw SlicingError("Invalid laser vector spacing or angle.");
    constexpr size_t max_vertices=2000000,max_segments=200000,max_rows=200000;
    if(grid){
        // Each orthogonal pass retains exact native clipping and independent
        // bounded work. Combined output has the same 200k segment hard cap.
        const double cross_angle=std::fmod(angle_degrees+90.,180.);
        auto first=plan_sla_laser_section_impl(section,spacing_mm,angle_degrees,false,contour_passes,contour_gap_mm,false,density_percent);
        const auto second=plan_sla_laser_section_impl(section,spacing_mm,cross_angle,false,contour_passes,contour_gap_mm,false,density_percent);
        if(second.hatches.size()>max_segments-first.contours.size()-first.hatches.size())
            throw SlicingError("Cross-grid vector analysis exceeds combined segment limit. Increase spacing.");
        first.grid=true;first.grid_primary_segments=first.hatches.size();
        first.hatches.insert(first.hatches.end(),second.hatches.begin(),second.hatches.end());
        first.hatch_length_mm+=second.hatch_length_mm;return first;
    }
    const double base_spacing=spacing_mm;
    spacing_mm=base_spacing*(100./density_percent);
    SLALaserVectorPlan result;result.base_spacing_mm=base_spacing;result.density_percent=density_percent;result.spacing_mm=spacing_mm;result.angle_degrees=concentric?0.:angle_degrees;result.concentric=concentric;
    result.requested_contour_passes=contour_passes;result.contour_gap_mm=contour_gap_mm;
    if(section.empty())return result;
    const double angle=(concentric?0.:angle_degrees)*std::acos(-1.)/180.;
    const Vec2d tangent(std::cos(angle),std::sin(angle)),normal(-std::sin(angle),std::cos(angle));
    double lo=std::numeric_limits<double>::infinity(),hi=-lo,xlo=lo,xhi=-lo;
    size_t vertices=0;
    auto ring=[&](const Polygon& p,bool emit){
        if(p.points.size()<3 || p.points.size()>max_vertices-vertices)
            throw SlicingError("Invalid or oversized laser vector contour.");
        vertices+=p.points.size();
        for(size_t i=0;i<p.points.size();++i){
            const auto& x=p.points[i];const auto& y=p.points[(i+1)%p.points.size()];
            const Vec2d u(unscaled<double>(x.x()),unscaled<double>(x.y()));
            const Vec2d v(unscaled<double>(y.x()),unscaled<double>(y.y()));
            if(!u.allFinite()||!v.allFinite()||u.cwiseAbs().maxCoeff()>1.e5||v.cwiseAbs().maxCoeff()>1.e5)
                throw SlicingError("Laser vector coordinates exceed analysis range.");
            lo=std::min(lo,normal.dot(u));hi=std::max(hi,normal.dot(u));
            xlo=std::min(xlo,tangent.dot(u));xhi=std::max(xhi,tangent.dot(u));
            const double len=(v-u).norm();
            if(len<=1.e-9||!emit)continue;
            if(result.contours.size()>=max_segments)throw SlicingError("Laser vector contour analysis exceeds segment limit.");
            result.contours.push_back({u,v});result.contour_length_mm+=len;
        }
    };
    for(const auto& p:section){
        const double area=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        if(!std::isfinite(area)||area<=0.)throw SlicingError("Invalid merged SLA section for laser vector analysis.");
        result.area_mm2+=area;
        ring(p.contour,contour_passes>0);for(const auto& hole:p.holes)ring(hole,contour_passes>0);
    }
    if(!std::isfinite(lo)||!std::isfinite(hi)||hi<=lo||xhi<=xlo)return result;
    // Keep the last actual nonempty offset as the fill region. Zero
    // contours emits no outline; all fill remains within the original section.
    ExPolygons inner;
    const ExPolygons* fill=&section;
    double fill_area=result.area_mm2;
    result.applied_contour_passes=contour_passes?1:0;
    for(size_t pass=1;pass<contour_passes;++pass){
        auto next=offset_ex(section,-float(scaled(double(pass)*contour_gap_mm)));
        if(next.empty())break;
        double area=0.;for(const auto& p:next)area+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
        if(!std::isfinite(area)||area<=0.||area>=fill_area)
            throw SlicingError("Invalid non-decreasing contour offset region.");
        for(const auto& p:next){ring(p.contour,true);for(const auto& hole:p.holes)ring(hole,true);}
        inner=std::move(next);fill=&inner;fill_area=area;++result.applied_contour_passes;
    }
    if(concentric){
        // Geometry only. Offset the original merged polygons, not a rounded
        // previous ring, so small offsets never accumulate raster drift.
        // Clipper shrinks exteriors and expands holes, and may split islands.
        const double extent=std::min(hi-lo,xhi-xlo);
        const double possible=std::ceil(extent/(2.*spacing_mm))+1.;
        if(!std::isfinite(possible)||possible>20000.||possible*double(vertices)>20000000.)
            throw SlicingError("Concentric vector layer exceeds analysis work limit. Increase spacing.");
        double previous_area=fill_area;
        size_t work=0;
        // With zero contours the outer ring belongs to fill, not contour.
        // With contours, omit their last coincident ring from the fill.
        for(size_t k=contour_passes?1:0;k<=size_t(possible);++k){
            const auto inset=k?offset_ex(*fill,-float(scaled(double(k)*spacing_mm))):*fill;
            if(inset.empty())return result;
            double area=0.;
            for(const auto& p:inset)area+=p.area()*SCALING_FACTOR*SCALING_FACTOR;
            if(!std::isfinite(area)||area<=0.||(k&&area>=previous_area))
                throw SlicingError("Invalid non-decreasing concentric vector region.");
            previous_area=area;
            auto add_ring=[&](const Polygon& polygon){
                if(polygon.points.size()<3||polygon.points.size()>max_vertices-work)
                    throw SlicingError("Concentric vector contour exceeds analysis work limit.");
                work+=polygon.points.size();
                for(size_t i=0;i<polygon.points.size();++i){
                    const auto& a=polygon.points[i];const auto& b=polygon.points[(i+1)%polygon.points.size()];
                    Vec2d u(unscaled<double>(a.x()),unscaled<double>(a.y())),v(unscaled<double>(b.x()),unscaled<double>(b.y()));
                    const double len=(v-u).norm();
                    if(!u.allFinite()||!v.allFinite()||!std::isfinite(len))
                        throw SlicingError("Invalid concentric vector segment.");
                    if(len<=1.e-9)continue;
                    if(result.contours.size()+result.hatches.size()>=max_segments)
                        throw SlicingError("Concentric vector analysis exceeds segment limit.");
                    result.hatches.push_back({u,v});result.hatch_length_mm+=len;
                }
            };
            for(const auto& p:inset){add_ring(p.contour);for(const auto& hole:p.holes)add_ring(hole);}
        }
        throw SlicingError("Concentric vector analysis did not reach an empty region within its limit.");
    }
    const int64_t first=int64_t(std::ceil(lo/spacing_mm-.5)),last=int64_t(std::floor(hi/spacing_mm-.5));
    if(last<first)return result; // too narrow for this sampling pitch; contours remain
    if(uint64_t(last-first+1)>max_rows || uint64_t(last-first+1)*vertices>20000000ULL)
        throw SlicingError("Laser vector layer exceeds analysis work limit. Increase spacing.");
    Polylines scan;
    scan.reserve(size_t(last-first+1));
    auto point=[](const Vec2d& v){return Point(scaled(v.x()),scaled(v.y()));};
    for(int64_t k=first;k<=last;++k) {
        const double y=(double(k)+.5)*spacing_mm;
        Polyline line;
        line.points={point(tangent*(xlo-1.)+normal*y),point(tangent*(xhi+1.)+normal*y)};
        scan.push_back(std::move(line));
    }
    // Exact native integer open-line clipping against actual merged
    // polygons, including holes/disconnected islands. Never connect gaps.
    const Polylines clipped=intersection_pl(scan,*fill);
    struct Hatch{int64_t row;double left;SLALaserVectorSegment segment;};
    std::vector<Hatch> ordered;
    for(const auto& line:clipped)for(size_t i=1;i<line.points.size();++i){
        const auto& p=line.points[i-1];const auto& q=line.points[i];
        Vec2d u(unscaled<double>(p.x()),unscaled<double>(p.y())),v(unscaled<double>(q.x()),unscaled<double>(q.y()));
        const double len=(v-u).norm();if(len<=1.e-9)continue;
        if(ordered.size()+result.contours.size()>=max_segments)throw SlicingError("Laser vector hatch exceeds segment limit.");
        const int64_t row=int64_t(std::llround(normal.dot((u+v)*.5)/spacing_mm-.5));
        if(row<first || row>last)throw SlicingError("Invalid clipped laser hatch row.");
        if(tangent.dot(u)>tangent.dot(v))std::swap(u,v);
        const double left=tangent.dot(u);
        if(row%2!=0)std::swap(u,v);
        ordered.push_back({row,left,{u,v}});result.hatch_length_mm+=len;
    }
    std::sort(ordered.begin(),ordered.end(),[](const auto& x,const auto& y){
        if(x.row!=y.row)return x.row<y.row;
        return x.row%2==0?x.left<y.left:x.left>y.left;
    });
    result.hatches.reserve(ordered.size());
    for(const auto& h:ordered)result.hatches.push_back(h.segment);
    return result;
}

SLALaserVectorPlan plan_sla_laser_section(const ExPolygons& section,double spacing_mm,double angle_degrees,bool concentric,
    size_t contour_passes,double contour_gap_mm,bool grid,double density_percent,double short_fill_threshold_mm)
{
    if(!std::isfinite(short_fill_threshold_mm)||short_fill_threshold_mm<0.||short_fill_threshold_mm>100.)
        throw SlicingError("Invalid short fill segment geometry threshold.");
    auto plan=plan_sla_laser_section_impl(section,spacing_mm,angle_degrees,concentric,contour_passes,contour_gap_mm,grid,density_percent);
    plan.short_fill_threshold_mm=short_fill_threshold_mm;
    if(short_fill_threshold_mm>0.)for(const auto& segment:plan.hatches)if(plan.is_short_fill(segment)){
        ++plan.short_fill_segments;plan.short_fill_length_mm+=(segment.end-segment.start).norm();
    }
    return plan;
}

double sla_laser_vector_angle(double base_angle_degrees,bool alternate,size_t layer_index)
{
    if(!std::isfinite(base_angle_degrees)||base_angle_degrees<0.||base_angle_degrees>=180.)
        throw SlicingError("Invalid laser vector base angle.");
    return std::fmod(base_angle_degrees+(alternate && (layer_index%2)?90.:0.),180.);
}

std::string sla_laser_vector_entry_name(size_t layer_index)
{
    std::ostringstream out;out.imbue(std::locale::classic());
    out<<"layer_"<<std::setw(6)<<std::setfill('0')<<layer_index+1<<".csv";return out.str();
}
SLALaserVectorPlan SLAPrint::laser_vector_layer(size_t index,double spacing_mm,double angle_degrees,bool concentric,size_t contour_passes,double contour_gap_mm,bool grid,double density_percent,double short_fill_threshold_mm,size_t first_layer_passes) const
{
    if(first_layer_passes<1||first_layer_passes>10)throw SlicingError("Invalid first layer geometric repetition count.");
    if(!exposure_stack_ready() || index>=m_printer_input.size())
        throw SlicingError(L("SLA layer images are incomplete. Slice the entire plate before exporting."));
    const auto& layer=m_printer_input[index];
    if(layer.slices().empty())throw SlicingError("Invalid merged SLA laser vector layer.");
    auto result=plan_sla_laser_section(layer.transformed_slices(),spacing_mm,angle_degrees,concentric,contour_passes,contour_gap_mm,grid,density_percent,short_fill_threshold_mm);
    result.layer_index=index;result.first_layer_passes_requested=first_layer_passes;result.geometry_passes=index==0?first_layer_passes:1;
    result.z_mm=unscaled<double>(layer.level())-.5*layer.slices().front().get().layer_height();
    return result;
}
std::string SLALaserVectorPlan::csv() const
{
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(6);
    out<<"# Geometry analysis only; not a printer job. No laser power, hardware timing or travel commands.\n";
    out<<"# Coordinates: native merged scene millimeters. No target-device transformation.\n";
    if(concentric)out<<"# Inward concentric rings; angle not applicable (recorded as zero).\n";
    if(grid)out<<"# Cross-grid: two independent clipped fill sets at orthogonal angles; no connecting travel segments.\n";
    if(density_percent!=100.)out<<"# Base spacing mm: "<<base_spacing_mm<<"; geometric fill density percent: "<<density_percent<<"; effective spacing mm: "<<spacing_mm<<"\n";
    if(requested_contour_passes!=1||contour_gap_mm!=.4)
        out<<"# Contour passes requested/applied: "<<requested_contour_passes<<'/'<<applied_contour_passes<<"; contour gap mm: "<<contour_gap_mm<<"\n";
    if(short_fill_threshold_mm>0.)out<<"# Short fill classification threshold mm: "<<short_fill_threshold_mm<<"; strict length below threshold; contours excluded.\n";
    if(first_layer_passes_requested!=1)out<<"# Geometric repetition only; requested first layer passes: "<<first_layer_passes_requested<<"; this layer: "<<geometry_passes<<"; weighted contour/fill/short lengths mm: "<<weighted_contour_length_mm()<<'/'<<weighted_fill_length_mm()<<'/'<<weighted_short_fill_length_mm()<<"; no duplicate coordinate records.\n";
    out<<"layer,z_mm,spacing_mm,angle_degrees,kind,x0_mm,y0_mm,x1_mm,y1_mm";
    if(short_fill_threshold_mm>0.)out<<",segment_length_mm,short_fill";
    out<<'\n';
    auto emit=[&](const std::vector<SLALaserVectorSegment>& segments,const char* kind,size_t begin,size_t end,double angle,bool fill){
        for(size_t i=begin;i<end;++i){const auto& segment=segments[i];out<<layer_index+1<<','<<z_mm<<','<<spacing_mm<<','<<angle<<','<<kind<<','
            <<segment.start.x()<<','<<segment.start.y()<<','<<segment.end.x()<<','<<segment.end.y();
            if(short_fill_threshold_mm>0.)out<<','<<(segment.end-segment.start).norm()<<','<<(fill&&is_short_fill(segment)?1:0);
            out<<'\n';}
    };
    emit(contours,"contour",0,contours.size(),angle_degrees,false);
    if(grid){
        if(grid_primary_segments>hatches.size())throw SlicingError("Invalid cross-grid segment split.");
        emit(hatches,"grid-primary",0,grid_primary_segments,angle_degrees,true);
        emit(hatches,"grid-cross",grid_primary_segments,hatches.size(),std::fmod(angle_degrees+90.,180.),true);
    }else emit(hatches,concentric?"concentric":"hatch",0,hatches.size(),angle_degrees,true);
    return out.str();
}

SLALaserVectorStackSummary SLAPrint::export_laser_vector_stack(Zipper& zip,double spacing_mm,double base_angle_degrees,
    bool alternate,const std::function<bool(size_t,size_t)>& progress,bool concentric,size_t contour_passes,double contour_gap_mm,bool grid,double density_percent,double short_fill_threshold_mm,size_t first_layer_passes) const
{
    if(first_layer_passes<1||first_layer_passes>10)throw SlicingError("Invalid first layer geometric repetition count.");
    if(!std::isfinite(short_fill_threshold_mm)||short_fill_threshold_mm<0.||short_fill_threshold_mm>100.)
        throw SlicingError("Invalid short fill segment geometry threshold.");
    if(!std::isfinite(density_percent)||density_percent<5.||density_percent>100.)
        throw SlicingError("Invalid geometric fill density.");
    if(grid&&(concentric||alternate))throw SlicingError("Cross-grid geometry does not use concentric or alternating modes.");
    if(!exposure_stack_ready() || m_printer_input.empty() || m_printer_input.size()>20000)
        throw SlicingError("SLA exposure stack is incomplete or exceeds vector analysis layer limit.");
    if(!std::isfinite(spacing_mm)||spacing_mm<.005||spacing_mm>5.)
        throw SlicingError("Invalid laser vector spacing.");
    sla_laser_vector_angle(base_angle_degrees,alternate,0);
    if(contour_passes>10||!std::isfinite(contour_gap_mm)||contour_gap_mm<.01||contour_gap_mm>3.)
        throw SlicingError("Invalid geometric contour count or spacing.");
    const bool custom_contours=contour_passes!=1||contour_gap_mm!=.4;
    const auto stamp=step_state_with_timestamp(slapsRasterize).timestamp;
    const size_t count=m_printer_input.size();
    auto unchanged=[&]{
        return exposure_stack_ready() && m_printer_input.size()==count &&
            step_state_with_timestamp(slapsRasterize).timestamp==stamp;
    };
    SLALaserVectorStackSummary summary;
    std::ostringstream manifest;manifest.imbue(std::locale::classic());manifest<<std::fixed<<std::setprecision(6);
    manifest<<(concentric?"layer,z_mm,spacing_mm,angle_degrees,area_mm2,contour_segments,concentric_segments,contour_length_mm,concentric_length_mm,file":"layer,z_mm,spacing_mm,angle_degrees,area_mm2,contour_segments,hatch_segments,contour_length_mm,hatch_length_mm,file");
    if(custom_contours)manifest<<",requested_contour_passes,applied_contour_passes,contour_gap_mm";
    if(grid)manifest<<",grid_primary_segments,grid_cross_segments,grid_cross_angle_degrees";
    if(density_percent!=100.)manifest<<",base_spacing_mm,density_percent";
    if(short_fill_threshold_mm>0.)manifest<<",short_fill_threshold_mm,short_fill_segments,short_fill_length_mm";
    if(first_layer_passes!=1)manifest<<",geometry_passes,weighted_contour_length_mm,weighted_fill_length_mm,weighted_short_fill_length_mm";
    manifest<<'\n';
    constexpr size_t segment_limit=2000000;
    uint64_t output_bytes=0;
    for(size_t i=0;i<count;++i){
        if(progress && !progress(i,count))return summary;
        if(!unchanged())throw SlicingError("SLA geometry changed during laser vector export.");
        const auto plan=laser_vector_layer(i,spacing_mm,concentric?0.:sla_laser_vector_angle(base_angle_degrees,alternate,i),concentric,contour_passes,contour_gap_mm,grid,density_percent,short_fill_threshold_mm,first_layer_passes);
        if(plan.contours.size()+plan.hatches.size()>segment_limit-summary.contour_segments-summary.hatch_segments)
            throw SlicingError("Laser vector stack exceeds total segment limit. Increase spacing or use individual layers.");
        const std::string name=sla_laser_vector_entry_name(i),bytes=plan.csv();
        output_bytes+=bytes.size();if(output_bytes>500ULL*1024*1024)throw SlicingError("Laser vector ZIP exceeds analysis output limit.");
        zip.add_entry(name,bytes.data(),bytes.size());
        manifest<<i+1<<','<<plan.z_mm<<','<<plan.spacing_mm<<','<<plan.angle_degrees<<','<<plan.area_mm2<<','
                <<plan.contours.size()<<','<<plan.hatches.size()<<','<<plan.contour_length_mm<<','<<plan.hatch_length_mm<<','<<name;
        if(custom_contours)manifest<<','<<plan.requested_contour_passes<<','<<plan.applied_contour_passes<<','<<plan.contour_gap_mm;
        if(grid)manifest<<','<<plan.grid_primary_segments<<','<<plan.hatches.size()-plan.grid_primary_segments<<','<<std::fmod(plan.angle_degrees+90.,180.);
        if(density_percent!=100.)manifest<<','<<plan.base_spacing_mm<<','<<plan.density_percent;
        if(short_fill_threshold_mm>0.)manifest<<','<<plan.short_fill_threshold_mm<<','<<plan.short_fill_segments<<','<<plan.short_fill_length_mm;
        if(first_layer_passes!=1)manifest<<','<<plan.geometry_passes<<','<<plan.weighted_contour_length_mm()<<','<<plan.weighted_fill_length_mm()<<','<<plan.weighted_short_fill_length_mm();
        manifest<<'\n';
        ++summary.layers;summary.contour_segments+=plan.contours.size();summary.hatch_segments+=plan.hatches.size();
        summary.contour_length_mm+=plan.contour_length_mm;summary.hatch_length_mm+=plan.hatch_length_mm;
        summary.short_fill_segments+=plan.short_fill_segments;summary.short_fill_length_mm+=plan.short_fill_length_mm;
        summary.weighted_contour_length_mm+=plan.weighted_contour_length_mm();summary.weighted_fill_length_mm+=plan.weighted_fill_length_mm();summary.weighted_short_fill_length_mm+=plan.weighted_short_fill_length_mm();
        summary.peak_area_mm2=std::max(summary.peak_area_mm2,plan.area_mm2);
    }
    if(progress && !progress(count,count))return summary;
    if(!unchanged())throw SlicingError("SLA geometry changed during laser vector export.");
    const std::string table=manifest.str();zip.add_entry("manifest.csv",table.data(),table.size());
    std::ostringstream readme;readme.imbue(std::locale::classic());readme<<std::fixed<<std::setprecision(6)
        <<"LASER SLA VECTOR GEOMETRY ANALYSIS ONLY - NOT A PRINTER JOB\n"
        <<"Native merged model/support/pad polygons in scene millimeters; no target-device coordinate transformation.\n"
        <<(concentric?"Contour boundaries and inward concentric rings only; no laser power, beam compensation, travel, speed or hardware commands.\n":"Contour boundaries and clipped hatch segments only; no laser power, beam compensation, travel, speed or hardware commands.\n")
        <<"Layers: "<<summary.layers;
    if(concentric)readme<<"\nMode: concentric inward offsets; angle not applicable"
        <<"\nConcentric spacing (mm): "<<spacing_mm*(100./density_percent);
    else readme<<"\nBase angle (deg): "<<base_angle_degrees<<"\nAlternate 90 degrees: "<<(alternate?"yes":"no")
        <<"\nHatch spacing (mm): "<<spacing_mm*(100./density_percent);
    readme<<"\nContour length (mm): "<<summary.contour_length_mm
        <<(concentric?"\nConcentric length (mm): ":"\nHatch length (mm): ")<<summary.hatch_length_mm<<"\nPeak area (mm2): "<<summary.peak_area_mm2<<"\n";
    if(grid)readme<<"Mode: cross-grid independent clipped fill sets; cross angle (deg): "<<std::fmod(base_angle_degrees+90.,180.)<<"\n";
    if(density_percent!=100.)readme<<"Base spacing (mm): "<<spacing_mm<<"\nGeometric fill density (percent): "<<density_percent<<"\nEffective spacing (mm): "<<spacing_mm*(100./density_percent)<<"\n";
    if(short_fill_threshold_mm>0.)readme<<"Short fill threshold (mm): "<<short_fill_threshold_mm<<"\nShort fill segments: "<<summary.short_fill_segments<<"\nShort fill length (mm): "<<summary.short_fill_length_mm<<"\nClassification only; no speed, power or device settings.\n";
    if(first_layer_passes!=1)readme<<"Geometric first-layer repetition only: "<<first_layer_passes<<"\nOrdinary layers: 1\nWeighted contour length (mm): "<<summary.weighted_contour_length_mm<<"\nWeighted fill length (mm): "<<summary.weighted_fill_length_mm<<"\nWeighted short fill length (mm): "<<summary.weighted_short_fill_length_mm<<"\nNo duplicated coordinate records or device timing/commands.\n";
    if(custom_contours)readme<<"Requested contour passes: "<<contour_passes<<"\nContour gap (mm): "<<contour_gap_mm<<"\nApplied counts per layer are in manifest.csv. Empty offsets retain the last nonempty fill region.\n";
    const std::string note=readme.str();zip.add_entry("README.txt",note.data(),note.size());
    summary.complete=true;return summary;
}
SLAPrintReport SLAPrint::print_report(double min_area_mm2) const
{
    if (!std::isfinite(min_area_mm2) || min_area_mm2 < 0.)
        throw SlicingError("Invalid SLA island area threshold.");
    if (!exposure_stack_ready() || m_print_statistics.layers_times.size() != m_printer_input.size())
        throw SlicingError(L("SLA layer images are incomplete. Slice the entire plate before exporting."));
    SLAPrintReport report;
    report.min_island_area_mm2 = min_area_mm2;
    const auto& stats = m_print_statistics;
    report.model_volume_mm3 = stats.objects_used_material;
    report.support_pad_volume_mm3 = stats.support_used_material;
    report.estimated_seconds = stats.estimated_print_time;
    report.fast_layers = stats.fast_layers_count;
    report.slow_layers = stats.slow_layers_count;
    if (!std::isfinite(report.model_volume_mm3) || !std::isfinite(report.support_pad_volume_mm3) ||
        !std::isfinite(report.estimated_seconds))
        throw SlicingError(L("Invalid SLA print statistics. Reslice the plate."));
    for (const auto* object : m_objects) {
        if (!object || object->instances().empty()) continue;
        ++report.objects;
        report.instances += object->instances().size();
    }
    report.layers.reserve(m_printer_input.size());
    const ExPolygons empty;
    const double area_scale = SCALING_FACTOR * SCALING_FACTOR;
    for (size_t i=0; i<m_printer_input.size(); ++i) {
        const auto& layer = m_printer_input[i];
        if (layer.slices().empty())
            throw SlicingError(L("Invalid SLA print statistics. Reslice the plate."));
        SLAPrintReportLayer row;
        row.thickness_mm = layer.slices().front().get().layer_height();
        const double top = unscaled<double>(layer.level()), bottom = top-row.thickness_mm;
        row.z_center_mm = top-row.thickness_mm*0.5;
        row.cycle_seconds = stats.layers_times[i];
        if (!std::isfinite(row.cycle_seconds) || row.cycle_seconds < 0. ||
            !std::isfinite(row.thickness_mm) || row.thickness_mm <= 0.)
            throw SlicingError(L("Invalid SLA print statistics. Reslice the plate."));
        for (const auto& polygon : layer.transformed_slices())
            row.area_mm2 += polygon.area()*area_scale;
        report.peak_area_mm2 = std::max(report.peak_area_mm2,row.area_mm2);
        if (i != 0 || bottom > 1e-5) {
            const bool contiguous = i > 0 &&
                std::abs(unscaled<double>(m_printer_input[i-1].level())-bottom)<=1e-5;
            const auto regions = find_sla_layer_islands(layer.transformed_slices(),
                contiguous ? m_printer_input[i-1].transformed_slices() : empty,min_area_mm2);
            row.island_regions=regions.size();
            for (const auto& region : regions) row.island_area_mm2 += region.area_mm2;
            if (!regions.empty()) ++report.affected_layers;
            report.disconnected_regions += row.island_regions;
            report.disconnected_area_mm2 += row.island_area_mm2;
        }
        report.layers.push_back(row);
    }
    return report;
}

void SLAPrintReport::export_zip(Zipper& zipper) const
{
    std::ostringstream summary, rows;
    summary.imbue(std::locale::classic());
    rows.imbue(std::locale::classic());
    summary << std::fixed << std::setprecision(6);
    rows << std::fixed << std::setprecision(6);
    summary << "metric,value,unit\n"
            << "objects," << objects << ",count\n"
            << "instances," << instances << ",count\n"
            << "exposure_layers," << layers.size() << ",count\n"
            << "fast_layers," << fast_layers << ",count\n"
            << "slow_layers," << slow_layers << ",count\n"
            << "estimated_time," << estimated_seconds << ",s\n"
            << "model_resin_volume," << model_volume_mm3 << ",mm3\n"
            << "support_pad_resin_volume," << support_pad_volume_mm3 << ",mm3\n"
            << "total_resin_volume," << model_volume_mm3+support_pad_volume_mm3 << ",mm3\n"
            << "peak_merged_layer_area," << peak_area_mm2 << ",mm2\n"
            << "island_area_threshold," << min_island_area_mm2 << ",mm2\n"
            << "affected_layers," << affected_layers << ",count\n"
            << "disconnected_regions," << disconnected_regions << ",count\n"
            << "disconnected_area," << disconnected_area_mm2 << ",mm2\n";
    rows << "layer,z_center_mm,thickness_mm,merged_area_mm2,estimated_cycle_seconds,island_regions,island_area_mm2\n";
    for (size_t i=0; i<layers.size(); ++i) {
        const auto& row=layers[i];
        rows << i+1 << ',' << row.z_center_mm << ',' << row.thickness_mm << ','
             << row.area_mm2 << ',' << row.cycle_seconds << ',' << row.island_regions
             << ',' << row.island_area_mm2 << '\n';
    }
    zipper.add_entry("summary.csv"); zipper << summary.str();
    zipper.add_entry("layers.csv"); zipper << rows.str();
    zipper.add_entry("README.txt");
    zipper << "SLA/LCD print analysis from the completed native merged plate.\n"
              "Volumes are estimated model and support/pad polygon volumes; excludes waste, resin in vat and calibration losses.\n"
              "Layer area is geometric, not anti-aliased pixel coverage. Cycle times are estimates, not measured printer timings.\n"
              "Islands are disconnected positive-area regions above the reported threshold. Weak connections may still fail.\n"
              "This report is not a printer job or a guarantee of successful printing.\n";
}

SLACavityWallPath analyze_sla_cavity_wall_path(const ExPolygons& model,const ExPolygons& cavity,const ExPolygons& layer_exterior,size_t pair_limit,size_t candidate_limit)
{
    SLACavityWallPath out;
    if(model.empty()||cavity.empty()||layer_exterior.empty())return out;
    pair_limit=std::min(pair_limit,size_t(100000));candidate_limit=std::min(candidate_limit,size_t(256));
    struct Candidate{Vec2d inside,outside;double length;size_t cavity_id,exterior_id;};
    std::vector<Candidate> candidates;
    auto physical=[](const Point& p){return Vec2d(unscaled<double>(p.x()),unscaled<double>(p.y()));};
    auto integer=[](const Vec2d& p){return Point(scaled(p.x()),scaled(p.y()));};
    auto project=[](const Vec2d& p,const Vec2d& a,const Vec2d& b){
        const Vec2d axis=b-a;const double q=axis.squaredNorm();
        return q>1.e-16?Vec2d(a+axis*std::clamp((p-a).dot(axis)/q,0.,1.)):a;
    };
    auto add=[&](const Vec2d& a,const Vec2d& b,size_t ci,size_t ei){
        const double length=(b-a).norm();
        if(a.allFinite()&&b.allFinite()&&std::isfinite(length)&&length>=.02)
            candidates.push_back({a,b,length,ci,ei});
    };
    // Only the selected real void's outer boundary and the holes of actual
    // frame-connected exterior air are examined. Other enclosed voids,
    // selected cavity's own material islands and padded frame edge cannot
    // be mistaken for an exterior opening.
    for(size_t ci=0;ci<cavity.size();++ci){
        const auto& inner=cavity[ci].contour.points;if(inner.size()<3)continue;
        for(size_t ei=0;ei<layer_exterior.size();++ei)for(const auto& ring:layer_exterior[ei].holes){
            const auto& outer=ring.points;if(outer.size()<3)continue;
            for(size_t i=0;i<inner.size();++i)for(size_t j=0;j<outer.size();++j){
                if(out.segment_pairs>=pair_limit){out.limited=true;return out;}
                ++out.segment_pairs;
                const Vec2d a=physical(inner[i]),b=physical(inner[(i+1)%inner.size()]),c=physical(outer[j]),d=physical(outer[(j+1)%outer.size()]);
                if((a-b).squaredNorm()<1.e-16||(c-d).squaredNorm()<1.e-16)continue;
                add(a,project(a,c,d),ci,ei);add(b,project(b,c,d),ci,ei);
                add(project(c,a,b),c,ci,ei);add(project(d,a,b),d,ci,ei);
                const Vec2d mid_inner=(a+b)*.5,mid_outer=(c+d)*.5;
                add(mid_inner,project(mid_inner,c,d),ci,ei);add(project(mid_outer,a,b),mid_outer,ci,ei);
            }
        }
    }
    out.evaluated=true;
    std::stable_sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.length<b.length;});
    const ExPolygons material=union_ex(model);
    std::vector<std::array<coord_t,4>> seen;
    for(const auto& c:candidates){
        const Point a=integer(c.inside),b=integer(c.outside);
        const std::array<coord_t,4> key{a.x(),a.y(),b.x(),b.y()};
        if(std::find(seen.begin(),seen.end(),key)!=seen.end())continue;
        if(out.verified_candidates>=candidate_limit){out.limited=true;break;}
        seen.push_back(key);++out.verified_candidates;
        const Vec2d ai=physical(a),bi=physical(b);const double length=(bi-ai).norm();
        if(length<.02)continue;
        const Vec2d direction=(bi-ai)/length;const double probe=std::min(.05,length*.25);
        if(!cavity[c.cavity_id].contains(integer(ai-direction*probe),false)||
           !layer_exterior[c.exterior_id].contains(integer(bi+direction*probe),false))continue;
        // The exact integer open-line clip proves that the selected
        // centerline crosses continuous material in this sampled section.
        // Interior probes reject boundary-tangent candidates as well.
        bool internal=true;
        for(double f:{.25,.5,.75}){
            const Point p=integer(ai+(bi-ai)*f);
            if(std::none_of(material.begin(),material.end(),[&](const ExPolygon& poly){return poly.contains(p,false);})) {internal=false;break;}
        }
        if(!internal)continue;
        Polyline line;line.points={a,b};
        const auto clipped=intersection_pl(Polylines{line},material);
        double actual=0.;
        for(const auto& part:clipped)for(size_t k=1;k<part.points.size();++k)actual+=(physical(part.points[k])-physical(part.points[k-1])).norm();
        if(std::abs(actual-length)>std::max(1.e-5,1.e-6*length))continue;
        out.valid=true;out.cavity_boundary=ai;out.exterior_boundary=bi;out.material_length_mm=actual;break;
    }
    return out;
}

SLACavityWallRayReview verify_sla_cavity_wall_ray(const TriangleMesh& original,const TriangleMesh& shell,
    const SLACavityWallPath& path,double z_mm,double tolerance_mm)
{
    SLACavityWallRayReview out;
    if(!path.valid||!path.cavity_boundary.allFinite()||!path.exterior_boundary.allFinite()||!std::isfinite(z_mm)||
        !std::isfinite(path.material_length_mm)||path.material_length_mm<.02||!std::isfinite(tolerance_mm)||tolerance_mm<=0.||tolerance_mm>.25)
        return out;
    if(original.empty()||shell.empty()){out.geometry_unavailable=true;return out;}
    if(original.its.indices.size()>500000||shell.its.indices.size()>500000||original.its.vertices.size()>1000000||shell.its.vertices.size()>1000000){
        out.limited=true;return out;
    }
    const Vec2d delta=path.cavity_boundary-path.exterior_boundary;const double length=delta.norm();
    if(!std::isfinite(length)||length<.02||std::abs(length-path.material_length_mm)>1.e-4)return out;
    const Vec2d unit=delta/length;const Vec3d inward(unit.x(),unit.y(),0.);
    const Vec3d predicted_entry(path.exterior_boundary.x(),path.exterior_boundary.y(),z_mm),
        predicted_exit(path.cavity_boundary.x(),path.cavity_boundary.y(),z_mm);
    constexpr double start_offset=.5;
    const Vec3d start=predicted_entry-inward*start_offset;
    struct Hit{double t;Vec3d point,normal;int sign;};
    auto collect=[&](const sla::IndexedMesh& mesh,double stop,std::vector<Hit>& result,size_t& count){
        const auto hits=mesh.query_ray_hits(start,inward);
        if(hits.size()>2048){out.limited=true;return false;}
        for(const auto& hit:hits){
            if(!hit.is_hit()||!std::isfinite(hit.distance())||hit.distance()<0.)continue;
            if(hit.distance()>stop)break;
            const Vec3d n=hit.normal();
            if(!n.allFinite()||n.squaredNorm()<1.e-12)return false;
            const Vec3d normal=n.normalized();const double dot=normal.dot(inward);
            if(!std::isfinite(dot)||std::abs(dot)<.1)return false; // grazing or ambiguous
            const int sign=dot>0.?1:-1;
            if(!result.empty()&&std::abs(hit.distance()-result.back().t)<=1.e-4){
                if(sign!=result.back().sign||normal.dot(result.back().normal)<.98)return false;
                continue; // consistent duplicate seam hit
            }
            result.push_back({hit.distance(),hit.position(),normal,sign});++count;
        }
        return true;
    };
    const sla::IndexedMesh original_index(original),shell_index(shell);
    std::vector<Hit> original_hits,shell_hits;
    out.evaluated=true;
    if(!collect(original_index,start_offset+tolerance_mm,original_hits,out.original_hits)||
       !collect(shell_index,start_offset+length+tolerance_mm,shell_hits,out.shell_hits))return out;
    if(original_hits.size()!=1||original_hits.front().sign!=-1||shell_hits.size()!=2||
       shell_hits[0].sign!=-1||shell_hits[1].sign!=1)return out;
    const auto& enter=original_hits.front();const auto& shell_enter=shell_hits.front();const auto& shell_exit=shell_hits.back();
    out.entry_error_mm=(shell_enter.point-predicted_entry).norm();out.exit_error_mm=(shell_exit.point-predicted_exit).norm();
    if(out.entry_error_mm>tolerance_mm||out.exit_error_mm>tolerance_mm||
       (enter.point-shell_enter.point).norm()>tolerance_mm||enter.normal.dot(shell_enter.normal)<.8||
       std::abs((shell_exit.t-shell_enter.t)-length)>2*tolerance_mm||shell_exit.t<=shell_enter.t)return out;
    out.entry=enter.point;out.exit=shell_exit.point;out.inward_axis=inward;out.outward_normal=enter.normal;
    out.wall_mm=shell_exit.t-shell_enter.t;out.angle_deg=std::acos(std::clamp(-enter.normal.dot(inward),-1.,1.))*180./PI;
    out.axis_eligible=std::isfinite(out.angle_deg)&&out.angle_deg<=60.+1.e-6;out.valid=true;
    return out;
}

SLACavityBoreReview verify_sla_cavity_bore_rays(const TriangleMesh& original,const TriangleMesh& shell,
    const SLACavityWallRayReview& center,double diameter_mm,double tolerance_mm)
{
    SLACavityBoreReview out;out.diameter_mm=diameter_mm;
    if(!center.valid||!center.axis_eligible||!center.entry.allFinite()||!center.exit.allFinite()||!center.inward_axis.allFinite()||
        !std::isfinite(center.wall_mm)||center.wall_mm<=.02||!std::isfinite(center.angle_deg)||center.angle_deg<0.||center.angle_deg>60.||
        !std::isfinite(diameter_mm)||diameter_mm<.5||diameter_mm>30.||!std::isfinite(tolerance_mm)||tolerance_mm<=0.||tolerance_mm>.25||
        original.empty()||shell.empty()||std::abs(center.inward_axis.norm()-1.)>1.e-6)return out;
    if(original.its.indices.size()>500000||shell.its.indices.size()>500000||original.its.vertices.size()>1000000||shell.its.vertices.size()>1000000){
        out.limited=true;return out;
    }
    const Vec3d axis=center.inward_axis;const double radius=diameter_mm*.5;
    const Vec3d reference=std::abs(axis.z())<.9?Vec3d::UnitZ():Vec3d::UnitX();
    const Vec3d u=axis.cross(reference).normalized(),v=axis.cross(u).normalized();
    const double start_offset=1.+radius*std::tan(center.angle_deg*PI/180.);
    const double max_depth=center.wall_mm+2.*radius+1.;
    if(!std::isfinite(start_offset)||start_offset>50.||max_depth>130.){out.limited=true;return out;}
    std::vector<Vec3d> offsets{Vec3d::Zero()};
    for(int ring=1;ring<=2;++ring){
        const int count=ring==1?16:32;const double radial=radius*ring*.5;
        for(int i=0;i<count;++i){const double theta=2.*PI*i/count;offsets.push_back(radial*(std::cos(theta)*u+std::sin(theta)*v));}
    }
    out.rays_expected=offsets.size();
    const sla::IndexedMesh original_index(original),shell_index(shell);
    struct Hit{double t;int sign;Vec3d normal;};struct Sample{double entry,exit,next;};
    std::vector<Sample> samples;samples.reserve(offsets.size());
    auto collect=[&](const sla::IndexedMesh& index,const Vec3d& start,std::vector<Hit>& hits){
        const auto raw=index.query_ray_hits(start,axis);
        if(raw.size()>2048){out.limited=true;return false;}
        for(const auto& x:raw){
            if(!x.is_hit()||!std::isfinite(x.distance())||x.distance()<0.)continue;
            if(x.distance()>start_offset+max_depth)break;
            if(!x.normal().allFinite()||x.normal().squaredNorm()<1.e-12)return false;
            const Vec3d n=x.normal().normalized();const double dot=n.dot(axis);
            if(std::abs(dot)<.1)return false;const int sign=dot>0.?1:-1;
            if(!hits.empty()&&std::abs(x.distance()-hits.back().t)<=1.e-4){
                if(sign!=hits.back().sign||n.dot(hits.back().normal)<.98)return false;continue;
            }
            hits.push_back({x.distance(),sign,n});
        }
        return true;
    };
    out.evaluated=true;
    double minimum_wall=std::numeric_limits<double>::infinity(),maximum_wall=0.,min_entry=0.,max_exit=0.;
    for(const Vec3d& offset:offsets){
        ++out.rays_checked;const Vec3d start=center.entry-axis*start_offset+offset;
        std::vector<Hit> raw,actual;
        if(!collect(original_index,start,raw)||!collect(shell_index,start,actual))return out;
        if(raw.empty()||actual.size()<2||raw.front().sign!=-1||actual[0].sign!=-1||actual[1].sign!=1||
            std::abs(raw[0].t-actual[0].t)>tolerance_mm||raw[0].normal.dot(actual[0].normal)<.8||
            raw[0].normal.dot(axis)>-.5+1.e-6||actual[1].t-actual[0].t<.02)return out;
        if(actual.size()>2&&actual[2].sign!=-1)return out;
        const double entry=actual[0].t-start_offset,exit=actual[1].t-start_offset,
            next=actual.size()>2?actual[2].t-start_offset:std::numeric_limits<double>::infinity();
        if(!std::isfinite(entry)||!std::isfinite(exit)||exit<=0.||exit>100.)return out;
        if(samples.empty()&&(std::abs(entry)>tolerance_mm||std::abs((exit-entry)-center.wall_mm)>2*tolerance_mm))return out;
        min_entry=std::min(min_entry,entry);max_exit=std::max(max_exit,exit);
        minimum_wall=std::min(minimum_wall,exit-entry);maximum_wall=std::max(maximum_wall,exit-entry);
        samples.push_back({entry,exit,next});++out.rays_valid;
    }
    const double depth=max_exit+.2,extension=-min_entry+.2;
    if(depth>100.||extension>50.||depth+.05>max_depth){out.limited=true;return out;}
    // Every sampled ray must reach void and remain free to the same inner
    // cap. A third entry at or before that cap invalidates the proposal.
    for(const auto& sample:samples)if(sample.exit>=depth||sample.next<=depth+.05)return out;
    out.valid=true;out.minimum_wall_mm=minimum_wall;out.maximum_wall_mm=maximum_wall;out.required_depth_mm=depth;out.outer_extension_mm=extension;
    return out;
}

SLACavityBoreClearance review_sla_bore_clearance(const SLACavityWallRayReview& center,const SLACavityBoreReview& bore,
    bool supports_enabled,const TriangleMesh* supports,bool pad_enabled,const TriangleMesh* pad)
{
    SLACavityBoreClearance out;
    if(!center.valid||!center.axis_eligible||!bore.valid||!center.entry.allFinite()||!center.inward_axis.allFinite()||
       center.entry.cwiseAbs().maxCoeff()>10000.||std::abs(center.inward_axis.norm()-1.)>1.e-6||
       !std::isfinite(bore.diameter_mm)||bore.diameter_mm<.5||bore.diameter_mm>30.||
       !std::isfinite(bore.required_depth_mm)||bore.required_depth_mm<=0.||bore.required_depth_mm>100.||
       !std::isfinite(bore.outer_extension_mm)||bore.outer_extension_mm<0.||bore.outer_extension_mm>50.)return out;
    constexpr int sides=32;constexpr double margin=.05;
    const Vec3d axis=center.inward_axis,reference=std::abs(axis.z())<.9?Vec3d::UnitZ():Vec3d::UnitX();
    const Vec3d u=axis.cross(reference).normalized(),v=axis.cross(u).normalized();
    const Vec3d start=center.entry-axis*(bore.outer_extension_mm+margin),end=center.entry+axis*(bore.required_depth_mm+margin);
    const double radius=(bore.diameter_mm*.5+margin)/std::cos(PI/sides);
    indexed_triangle_set prism;
    for(int ring=0;ring<2;++ring)for(int k=0;k<sides;++k){
        const double t=2.*PI*k/sides;const Vec3d point=(ring?end:start)+radius*(std::cos(t)*u+std::sin(t)*v);
        prism.vertices.push_back(point.cast<float>());
    }
    for(int k=0;k<sides;++k){
        const int next=(k+1)%sides;
        prism.indices.emplace_back(k,next,sides+next);prism.indices.emplace_back(k,sides+next,sides+k);
    }
    for(int k=1;k<sides-1;++k){prism.indices.emplace_back(0,k+1,k);prism.indices.emplace_back(sides,sides+k,sides+k+1);}
    TriangleMesh envelope(std::move(prism));const auto bounds=envelope.bounding_box();
    auto check=[&](bool enabled,const TriangleMesh* mesh){
        SLABoreObstacleReview result;
        if(!enabled){result.status=SLABoreObstacleStatus::Disabled;return result;}
        if(!mesh||mesh->empty())return result;
        if(mesh->its.indices.size()>250000||mesh->its.vertices.size()>500000){result.limited=true;result.status=SLABoreObstacleStatus::Unverified;return result;}
        if(std::any_of(mesh->its.vertices.begin(),mesh->its.vertices.end(),[](const Vec3f& v){return !v.allFinite()||v.cwiseAbs().maxCoeff()>1.e7f;})||
           std::any_of(mesh->its.indices.begin(),mesh->its.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh->its.vertices.size();})){
            result.status=SLABoreObstacleStatus::Unverified;return result;
        }
        const auto obstacle=mesh->bounding_box();
        if((bounds.max.array()+1.e-4<obstacle.min.array()).any()||(obstacle.max.array()+1.e-4<bounds.min.array()).any()){
            result.status=SLABoreObstacleStatus::Separated;return result;
        }
        result.exact_attempted=true;
        auto exact=MeshBoolean::sla_validated_boolean(envelope,*mesh,MeshBoolean::SLABooleanOperation::Intersection);
        if(!exact.valid){auto normalized=MeshBoolean::sla_union_closed_shells_for_analysis(*mesh);result.limited=normalized.limited;
            if(normalized.valid&&normalized.changed)exact=MeshBoolean::sla_validated_boolean(envelope,TriangleMesh(std::move(normalized.mesh)),MeshBoolean::SLABooleanOperation::Intersection);}
        if(!exact.valid||!std::isfinite(exact.result_volume)||exact.result_volume<0.){result.status=SLABoreObstacleStatus::Unverified;return result;}
        result.overlap_mm3=exact.result_volume;result.status=exact.result_volume>0.?SLABoreObstacleStatus::EnvelopeOverlap:SLABoreObstacleStatus::Separated;
        return result;
    };
    out.evaluated=true;out.support=check(supports_enabled,supports);out.pad=check(pad_enabled,pad);
    const auto clear=[](SLABoreObstacleStatus s){return s==SLABoreObstacleStatus::Disabled||s==SLABoreObstacleStatus::Separated;};
    out.clear=clear(out.support.status)&&clear(out.pad.status);return out;
}

SLACavityBoreSolidReview review_sla_bore_solid(const TriangleMesh& shell,const SLACavityWallRayReview& center,const SLACavityBoreReview& bore)
{
    SLACavityBoreSolidReview out;
    if(!center.valid||!center.axis_eligible||!bore.valid||!center.entry.allFinite()||!center.inward_axis.allFinite()||
       center.entry.cwiseAbs().maxCoeff()>10000.||std::abs(center.inward_axis.norm()-1.)>1.e-6||shell.empty()||
       !std::isfinite(bore.diameter_mm)||bore.diameter_mm<.5||bore.diameter_mm>30.||
       !std::isfinite(bore.required_depth_mm)||bore.required_depth_mm<=0.||bore.required_depth_mm>100.||
       !std::isfinite(bore.outer_extension_mm)||bore.outer_extension_mm<.1||bore.outer_extension_mm>50.)return out;
    // Four bounded exact native intersections; reject expensive or unavailable
    // meshes rather than presenting an apparent zero material volume.
    if(shell.its.indices.size()>100000||shell.its.vertices.size()>200000){out.limited=true;return out;}
    constexpr int sides=32;constexpr double slack=.002,cap_margin=.05;
    const Vec3d axis=center.inward_axis,reference=std::abs(axis.z())<.9?Vec3d::UnitZ():Vec3d::UnitX();
    const Vec3d u=axis.cross(reference).normalized(),v=axis.cross(u).normalized();
    const double radius=bore.diameter_mm*.5;
    auto prism=[&](double low,double high,double r){
        indexed_triangle_set its;
        for(int ring=0;ring<2;++ring)for(int k=0;k<sides;++k){
            const double t=2.*PI*k/sides;const Vec3d point=center.entry+axis*(ring?high:low)+r*(std::cos(t)*u+std::sin(t)*v);
            its.vertices.push_back(point.cast<float>());
        }
        for(int k=0;k<sides;++k){const int l=(k+1)%sides;its.indices.emplace_back(k,l,sides+l);its.indices.emplace_back(k,sides+l,sides+k);}
        for(int k=1;k<sides-1;++k){its.indices.emplace_back(0,k+1,k);its.indices.emplace_back(sides,sides+k,sides+k+1);}
        return TriangleMesh(std::move(its));
    };
    const double low=-bore.outer_extension_mm,high=bore.required_depth_mm;
    const auto inner=prism(low,high,radius-slack),outer=prism(low,high,(radius+slack)/std::cos(PI/sides));
    const auto outer_cap=prism(low-cap_margin,low+cap_margin,(radius+cap_margin)/std::cos(PI/sides));
    const auto inner_cap=prism(high-cap_margin,high+cap_margin,(radius+cap_margin)/std::cos(PI/sides));
    auto overlap=[&](const TriangleMesh& operand){return MeshBoolean::sla_validated_boolean(operand,shell,MeshBoolean::SLABooleanOperation::Intersection);};
    out.evaluated=true;
    const auto a=overlap(inner),b=overlap(outer),c=overlap(outer_cap),d=overlap(inner_cap);
    auto usable=[](const auto& result){return result.valid&&std::isfinite(result.result_volume)&&result.result_volume>=0.;};
    if(!usable(a)||!usable(b)||!usable(c)||!usable(d)||a.result_volume<=0.||a.result_volume>b.result_volume+1.e-5)return out;
    out.inscribed_material_mm3=a.result_volume;out.circumscribed_material_mm3=b.result_volume;
    out.outer_cap_overlap_mm3=c.result_volume;out.inner_cap_overlap_mm3=d.result_volume;
    out.outer_cap_clear=c.empty;out.inner_cap_clear=d.empty;out.valid=true;
    return out;
}

Pointf3s sla_bore_candidate_wireframe(const SLACavityWallRayReview& center,const SLACavityBoreReview& bore)
{
    Pointf3s lines;
    if(!center.valid||!center.axis_eligible||!bore.valid||!center.entry.allFinite()||!center.inward_axis.allFinite()||
       center.entry.cwiseAbs().maxCoeff()>10000.||std::abs(center.inward_axis.norm()-1.)>1.e-6||
       !std::isfinite(bore.diameter_mm)||bore.diameter_mm<.5||bore.diameter_mm>30.||
       !std::isfinite(bore.required_depth_mm)||bore.required_depth_mm<=0.||bore.required_depth_mm>100.||
       !std::isfinite(bore.outer_extension_mm)||bore.outer_extension_mm<0.||bore.outer_extension_mm>50.)return lines;
    constexpr int sides=32;
    const Vec3d axis=center.inward_axis,reference=std::abs(axis.z())<.9?Vec3d::UnitZ():Vec3d::UnitX();
    const Vec3d u=axis.cross(reference).normalized(),v=axis.cross(u).normalized();
    const Vec3d a=center.entry-axis*bore.outer_extension_mm,b=center.entry+axis*bore.required_depth_mm;
    std::array<Vec3d,sides> low,high;
    for(int k=0;k<sides;++k){const double t=2.*PI*k/sides;const Vec3d radial=(bore.diameter_mm*.5)*(std::cos(t)*u+std::sin(t)*v);low[k]=a+radial;high[k]=b+radial;}
    lines.reserve(2*(3*sides+1));
    for(int k=0;k<sides;++k){const int n=(k+1)%sides;
        lines.push_back(low[k]);lines.push_back(low[n]);lines.push_back(high[k]);lines.push_back(high[n]);
        lines.push_back(low[k]);lines.push_back(high[k]);
    }
    lines.push_back(a);lines.push_back(b);return lines;
}

SLACavityReport analyze_sla_cavities(const std::vector<SLACavityLayerView>& layers,size_t pair_limit,bool include_volume,size_t pocket_layer,double vent_area_threshold_mm2,size_t cavity_component,size_t cavity_layer)
{
    SLACavityReport report;
    report.layers=layers.size();
    if(!std::isfinite(vent_area_threshold_mm2)||vent_area_threshold_mm2<0.||vent_area_threshold_mm2>1000.){report.invalid_layers=true;return report;}
    report.vent_area_threshold_mm2=vent_area_threshold_mm2;
    if (layers.empty()) { report.invalid_layers=true; return report; }
    if (layers.size()>20000) { report.limited=true; return report; }
    pair_limit=std::min(pair_limit,size_t(500000));
    BoundingBox frame;
    size_t input_vertices=0;
    for (size_t i=0;i<layers.size();++i) {
        const auto& layer=layers[i];
        if (!layer.model || !std::isfinite(layer.z_mm) || !std::isfinite(layer.thickness_mm) || layer.thickness_mm<=0. ||
            (i && (layer.z_mm<=layers[i-1].z_mm ||
                std::abs(layer.z_mm-layer.thickness_mm*0.5-
                         layers[i-1].z_mm-layers[i-1].thickness_mm*0.5)>1e-4))) {
            report.invalid_layers=true; return report;
        }
        for (const auto& poly:*layer.model) {
            input_vertices+=poly.contour.points.size();
            for (const auto& hole:poly.holes) input_vertices+=hole.points.size();
            if (input_vertices>2000000) { report.limited=true; return report; }
            if (!poly.contour.points.empty()) frame.merge(poly.contour.bounding_box());
        }
    }
    if (!frame.defined) { report.invalid_layers=true; return report; }
    // Keep the clipping rectangle strictly outside all model sections.
    const coord_t margin=scaled(1.);
    const coord_t safe=std::numeric_limits<coord_t>::max()/4;
    if (frame.min.x()<-safe || frame.min.y()<-safe || frame.max.x()>safe || frame.max.y()>safe) {
        report.invalid_layers=true; return report;
    }
    frame.min-=Point(margin,margin);
    frame.max+=Point(margin,margin);
    Polygon rectangle;
    rectangle.points={frame.min,Point(frame.max.x(),frame.min.y()),frame.max,Point(frame.min.x(),frame.max.y())};

    struct Node {
        size_t parent=0, rank=0, vent_parent=0,vent_rank=0;
        bool exterior=false, inner=false, vent_exterior=false;
        bool prefix_exterior=false, unvented_at_layer=false;
        size_t layer_id=0;
        SLACavityFinding section;
    };
    struct Region { size_t id; BoundingBox bounds; ExPolygon geometry; };
    std::vector<Node> nodes;
    std::vector<Region> prev;
    size_t output_vertices=0;
    auto root=[&](size_t i) {
        while (nodes[i].parent!=i) {
            nodes[i].parent=nodes[nodes[i].parent].parent;
            i=nodes[i].parent;
        }
        return i;
    };
    auto join=[&](size_t a,size_t b) {
        a=root(a); b=root(b);
        if (a==b) return;
        if (nodes[a].rank<nodes[b].rank) std::swap(a,b);
        nodes[b].parent=a;
        nodes[a].prefix_exterior |= nodes[b].prefix_exterior;
        if (nodes[a].rank==nodes[b].rank) ++nodes[a].rank;
    };
    auto vent_root=[&](size_t i){
        while(nodes[i].vent_parent!=i){nodes[i].vent_parent=nodes[nodes[i].vent_parent].vent_parent;i=nodes[i].vent_parent;}
        return i;
    };
    auto join_vent=[&](size_t a,size_t b){
        a=vent_root(a);b=vent_root(b);if(a==b)return;
        if(nodes[a].vent_rank<nodes[b].vent_rank)std::swap(a,b);
        nodes[b].vent_parent=a;nodes[a].vent_exterior|=nodes[b].vent_exterior;
        if(nodes[a].vent_rank==nodes[b].vent_rank)++nodes[a].vent_rank;
    };
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    for (size_t i=0;i<layers.size();++i) {
        const auto& layer=layers[i];
        // Subtract the actual filled material, including holes and islands.
        // Exterior air has a contour touching the padded frame.
        auto air=diff_ex(rectangle,*layer.model);
        std::vector<Region> current;
        current.reserve(air.size());
        for (auto& poly:air) {
            const double area=poly.area()*area_scale;
            if (poly.contour.points.empty() || area<=0.) continue;
            output_vertices+=poly.contour.points.size();
            for (const auto& hole:poly.holes) output_vertices+=hole.points.size();
            if (output_vertices>3000000 || nodes.size()>=100000) { report.limited=true; return report; }
            const BoundingBox bb=poly.contour.bounding_box();
            const bool at_frame=bb.min.x()<=frame.min.x() || bb.min.y()<=frame.min.y() ||
                                bb.max.x()>=frame.max.x() || bb.max.y()>=frame.max.y();
            const size_t id=nodes.size();
            Node node;
            node.parent=id; node.vent_parent=id;node.inner=!at_frame;
            node.exterior=at_frame || i==0 || i+1==layers.size();node.vent_exterior=node.exterior;
            // The future top of the finished part is NOT an existing
            // vent during printing. The lower boundary and side exterior
            // are the only exterior seeds in the already-built prefix.
            node.prefix_exterior=at_frame || i==0;
            node.layer_id=i;
            if (node.inner) {
                ++report.inner_void_sections;
                const Point center=bb.center();
                node.section={area*layer.thickness_mm,layer.z_mm-layer.thickness_mm*0.5,
                    layer.z_mm+layer.thickness_mm*0.5,area,unscaled<double>(center.x()),unscaled<double>(center.y()),1};
                node.section.peak_z_mm=layer.z_mm;
                node.section.peak_section=poly;
            }
            nodes.push_back(std::move(node));
            current.push_back({id,bb,std::move(poly)});
        }
        // Positive-area overlap across contiguous Z layers forms a path;
        // a point/edge contact is not assumed to provide a fluid opening.
        for (const auto& a:current) for (const auto& b:prev) {
            if (report.pair_checks>=pair_limit) { report.limited=true; return report; }
            ++report.pair_checks;
            if (!a.bounds.overlap(b.bounds)) continue;
            const auto overlap=intersection_ex(a.geometry,b.geometry);
            double largest=0.;
            for(const auto& opening:overlap)largest=std::max(largest,opening.area()*area_scale);
            if(largest>0.)join(a.id,b.id);
            // Use the largest single connected crossing, not the combined
            // area of disconnected tiny openings. Side openings within
            // a single layer are not width/flow validated by this graph.
            if(vent_area_threshold_mm2>0.&&largest>0.&&largest>=vent_area_threshold_mm2-1.e-9*std::max(1.,vent_area_threshold_mm2))
                join_vent(a.id,b.id);
        }
        // All joins from this layer must finish before classification:
        // a new branch can connect to an earlier vent through another
        // current section. Keep the historical result even if a later
        // layer eventually connects this component to exterior.
        for (const auto& region:current)
            nodes[region.id].unvented_at_layer =
                nodes[region.id].inner && !nodes[root(region.id)].prefix_exterior;
        ++report.checked_layers;
        report.void_sections=nodes.size();
        prev=std::move(current);
    }

    struct Component { bool exterior=false; SLACavityFinding finding; std::vector<size_t> section_nodes; };
    std::vector<Component> groups(nodes.size());
    for(size_t i=0;i<nodes.size();++i) {
        auto& group=groups[root(i)];
        const auto& node=nodes[i];
        group.exterior|=node.exterior;
        if (!node.inner) continue;
        if (include_volume||cavity_component) group.section_nodes.push_back(i);
        auto& a=group.finding;
        const auto& b=node.section;
        a.volume_mm3+=b.volume_mm3;
        if (!a.sections) { a.bottom_z_mm=b.bottom_z_mm; a.top_z_mm=b.top_z_mm; }
        else { a.bottom_z_mm=std::min(a.bottom_z_mm,b.bottom_z_mm); a.top_z_mm=std::max(a.top_z_mm,b.top_z_mm); }
        a.sections+=b.sections;
        if (b.peak_area_mm2>a.peak_area_mm2) {
            a.peak_area_mm2=b.peak_area_mm2; a.peak_x_mm=b.peak_x_mm; a.peak_y_mm=b.peak_y_mm;
            a.peak_z_mm=b.peak_z_mm; a.peak_section=b.peak_section;
        }
    }
    if(vent_area_threshold_mm2>0.){
        std::vector<bool> counted(nodes.size(),false);
        report.restricted_vent_area_by_layer.assign(layers.size(),0.);
        for(size_t i=0;i<nodes.size();++i){
            const auto& node=nodes[i];if(!node.inner||!groups[root(i)].exterior)continue;
            const size_t restricted=vent_root(i);
            if(nodes[restricted].vent_exterior)continue;
            ++report.restricted_vent_sections;report.restricted_vent_volume_mm3+=node.section.volume_mm3;
            report.restricted_vent_area_by_layer[node.layer_id]+=node.section.peak_area_mm2;
            if(!counted[restricted]){counted[restricted]=true;++report.restricted_vent_components;}
        }
        for(size_t i=0;i<layers.size();++i){
            const double area=report.restricted_vent_area_by_layer[i];
            if(area<=0.)continue;
            ++report.restricted_vent_layers;
            if(area>report.restricted_vent_peak_area_mm2){
                report.restricted_vent_peak_area_mm2=area;
                report.restricted_vent_peak_layer=i+1;
                report.restricted_vent_peak_z_mm=layers[i].z_mm;
            }
        }
    }
    if(vent_area_threshold_mm2>0.){
        auto collect_vent=[&](size_t layer,ExPolygons& polys,bool& limited){
            if(!layer||layer>layers.size()||report.restricted_vent_area_by_layer[layer-1]<=0.)return;
            constexpr size_t max_regions=100,max_vertices=100000;
            size_t vertices=0;
            for(size_t i=0;i<nodes.size();++i){
                const auto& node=nodes[i];
                if(!node.inner||node.layer_id+1!=layer||!groups[root(i)].exterior||nodes[vent_root(i)].vent_exterior)continue;
                const auto& poly=node.section.peak_section;
                size_t n=poly.contour.points.size();for(const auto& hole:poly.holes)n+=hole.points.size();
                if(n<3||n>max_vertices-vertices||polys.size()>=max_regions){
                    polys.clear();limited=true;break;
                }
                vertices+=n;polys.push_back(poly);
            }
        };
        collect_vent(report.restricted_vent_peak_layer,report.restricted_vent_peak_outlines,report.restricted_vent_peak_limited);
        if(pocket_layer&&pocket_layer<=layers.size()){
            report.restricted_vent_selected_layer=pocket_layer;
            report.restricted_vent_selected_area_mm2=report.restricted_vent_area_by_layer[pocket_layer-1];
            report.restricted_vent_selected_z_mm=layers[pocket_layer-1].z_mm;
            if(pocket_layer==report.restricted_vent_peak_layer){
                report.restricted_vent_selected_outlines=report.restricted_vent_peak_outlines;
                report.restricted_vent_selected_limited=report.restricted_vent_peak_limited;
            }else collect_vent(pocket_layer,report.restricted_vent_selected_outlines,report.restricted_vent_selected_limited);
        }
    }
    // Only eventually exterior-connected components are counted here;
    // completely enclosed cavities are reported by the original analysis.
    // Peak area is the sum of disjoint unvented sections at one actual layer.
    std::vector<double> temporary_area(layers.size(),0.);
    for (size_t i=0;i<nodes.size();++i) {
        const auto& node=nodes[i];
        if (!node.unvented_at_layer || !groups[root(i)].exterior) continue;
        ++report.temporary_pocket_sections;
        temporary_area[node.layer_id]+=node.section.peak_area_mm2;
    }
    for (size_t i=0;i<temporary_area.size();++i) {
        if (temporary_area[i]<=0.) continue;
        ++report.temporary_pocket_layers;
        report.temporary_pocket_affected_layers.push_back(i+1);
        if (temporary_area[i]>report.temporary_pocket_peak_area_mm2) {
            report.temporary_pocket_peak_area_mm2=temporary_area[i];
            report.temporary_pocket_peak_layer=i+1;
            report.temporary_pocket_peak_z_mm=layers[i].z_mm;
        }
    }
    auto extract_pocket_outline=[&](size_t layer,ExPolygons& outlines,bool& limited) {
        if (!layer || layer>layers.size() || temporary_area[layer-1]<=0.) return;
        constexpr size_t max_peak_regions=100,max_peak_vertices=100000;
        size_t vertices=0;
        for (size_t i=0;i<nodes.size();++i) {
            const auto& node=nodes[i];
            if (!node.unvented_at_layer || node.layer_id+1!=layer ||
                !groups[root(i)].exterior) continue;
            const auto& poly=node.section.peak_section;
            size_t count=poly.contour.points.size();
            for (const auto& hole:poly.holes) count+=hole.points.size();
            if (count<3 || count>max_peak_vertices-vertices || outlines.size()>=max_peak_regions) {
                limited=true;
                outlines.clear();
                break;
            }
            vertices+=count;
            outlines.push_back(poly);
        }
    };
    extract_pocket_outline(report.temporary_pocket_peak_layer,report.temporary_pocket_peak_outlines,
        report.temporary_pocket_outlines_limited);
    // Explicit risk layer browsing never silently shows the peak instead.
    // A valid non-risk layer has zero area and no outline; out-of-range
    // requests are not clamped to a misleading neighboring layer.
    if (pocket_layer && pocket_layer<=layers.size()) {
        report.temporary_pocket_selected_layer=pocket_layer;
        report.temporary_pocket_selected_area_mm2=temporary_area[pocket_layer-1];
        report.temporary_pocket_selected_z_mm=layers[pocket_layer-1].z_mm;
        if(pocket_layer==report.temporary_pocket_peak_layer) {
            report.temporary_pocket_selected_outlines=report.temporary_pocket_peak_outlines;
            report.temporary_pocket_selected_limited=report.temporary_pocket_outlines_limited;
        } else extract_pocket_outline(pocket_layer,report.temporary_pocket_selected_outlines,
            report.temporary_pocket_selected_limited);
    }
    std::vector<const Component*> enclosed;
    for (const auto& group:groups) {
        if (!group.finding.sections) continue;
        if (group.exterior) { report.exterior_connected_inner_sections+=group.finding.sections; continue; }
        ++report.enclosed_components;
        report.enclosed_volume_mm3+=group.finding.volume_mm3;
        enclosed.push_back(&group);
    }
    std::stable_sort(enclosed.begin(),enclosed.end(),
        [](const auto* a,const auto* b){return a->finding.volume_mm3>b->finding.volume_mm3;});
    if (enclosed.size()>100) enclosed.resize(100);
    report.findings.reserve(enclosed.size());
    for (const auto* group:enclosed) report.findings.push_back(group->finding);

    report.selected_cavity=cavity_component;
    if(cavity_component&&cavity_component<=enclosed.size()){
        const auto& group=*enclosed[cavity_component-1];
        report.selected_cavity_valid=true;
        report.selected_cavity_area_by_layer.assign(layers.size(),0.);
        for(const size_t id:group.section_nodes){
            const auto& node=nodes[id];
            report.selected_cavity_area_by_layer[node.layer_id]+=node.section.peak_area_mm2;
        }
        for(size_t i=0;i<layers.size();++i){
            const double area=report.selected_cavity_area_by_layer[i];
            if(area<=0.)continue;
            if(!report.selected_cavity_first_layer)report.selected_cavity_first_layer=i+1;
            report.selected_cavity_last_layer=i+1;++report.selected_cavity_layers;
            if(area>report.selected_cavity_peak_area_mm2){
                report.selected_cavity_peak_area_mm2=area;report.selected_cavity_peak_layer=i+1;
            }
        }
        const size_t selected=cavity_layer?cavity_layer:report.selected_cavity_peak_layer;
        if(selected&&selected<=layers.size()){
            report.selected_cavity_layer=selected;
            report.selected_cavity_area_mm2=report.selected_cavity_area_by_layer[selected-1];
            report.selected_cavity_z_mm=layers[selected-1].z_mm;
            constexpr size_t max_regions=100,max_vertices=100000;size_t vertices=0;
            for(const size_t id:group.section_nodes){
                const auto& node=nodes[id];if(node.layer_id+1!=selected)continue;
                const auto& poly=node.section.peak_section;
                size_t count=poly.contour.points.size();for(const auto& hole:poly.holes)count+=hole.points.size();
                if(count<3||count>max_vertices-vertices||report.selected_cavity_outlines.size()>=max_regions){
                    report.selected_cavity_outlines.clear();report.selected_cavity_outline_limited=true;break;
                }
                vertices+=count;report.selected_cavity_outlines.push_back(poly);
            }
            if(!report.selected_cavity_outline_limited&&!report.selected_cavity_outlines.empty()){
                auto exterior=diff_ex(rectangle,*layers[selected-1].model);
                exterior.erase(std::remove_if(exterior.begin(),exterior.end(),[&](const ExPolygon& poly){
                    const auto bb=poly.contour.bounding_box();
                    return !(bb.min.x()<=frame.min.x()||bb.min.y()<=frame.min.y()||bb.max.x()>=frame.max.x()||bb.max.y()>=frame.max.y());
                }),exterior.end());
                report.selected_cavity_wall_path=analyze_sla_cavity_wall_path(*layers[selected-1].model,report.selected_cavity_outlines,exterior);
            }
        }
    }

    // Optional complete discretized void surfaces. Use the actual cross
    // sections, never interpolate a box or fill a peak contour through Z.
    // Side walls extrude each printed slab; exact exposed cap differences
    // remove faces shared by adjacent sections, including branch/merge cases.
    if (include_volume) {
        constexpr size_t max_triangles=150000,max_work_vertices=100000,max_layer_vertices=10000;
        size_t work=0;
        report.volumes_limited=report.enclosed_components>enclosed.size();
        for (size_t group_id=0;group_id<enclosed.size();++group_id) {
            const auto& group=*enclosed[group_id];
            struct Slab { double low=0.,high=0.; ExPolygons polys; size_t vertices=0; };
            std::vector<Slab> slabs;
            size_t verts=0;
            bool valid=true;
            for (const size_t id:group.section_nodes) {
                const auto& s=nodes[id].section;
                const auto& poly=s.peak_section;
                size_t n=poly.contour.points.size();
                for (const auto& h:poly.holes) n+=h.points.size();
                if (n>max_work_vertices-verts) {valid=false;break;}
                verts+=n;
                if (slabs.empty() || std::abs(slabs.back().low-s.bottom_z_mm)>1e-8)
                    slabs.push_back({s.bottom_z_mm,s.top_z_mm,{},0});
                slabs.back().vertices+=n;
                if (slabs.back().vertices>max_layer_vertices) {valid=false;break;}
                slabs.back().polys.push_back(poly);
            }
            if (!valid || slabs.empty() || verts>max_work_vertices-work ||
                verts*2>max_triangles-report.volume_triangle_count) {
                report.volumes_limited=true; continue;
            }
            work+=verts;
            // Existing connectivity allows only a tiny numeric difference at
            // slab boundaries. Use a shared plane to avoid display seams.
            for(size_t i=1;i<slabs.size();++i) {
                if (std::abs(slabs[i-1].high-slabs[i].low)>1e-4) {valid=false;break;}
                const double shared=.5*(slabs[i-1].high+slabs[i].low);
                slabs[i-1].high=slabs[i].low=shared;
            }
            Pointf3s triangles;
            const size_t remaining=max_triangles-report.volume_triangle_count;
            auto add=[&](const Vec3d& a,const Vec3d& b,const Vec3d& c) {
                if (triangles.size()/3>=remaining || !a.allFinite() || !b.allFinite() || !c.allFinite()) {
                    valid=false;return;
                }
                triangles.push_back(a);triangles.push_back(b);triangles.push_back(c);
            };
            auto side=[&](const Polygon& ring,double low,double high,bool hole) {
                const bool reverse=ring.is_clockwise()!=hole;
                for (size_t j=0;valid && j<ring.points.size();++j) {
                    const size_t k=(j+1)%ring.points.size();
                    const auto& a=ring.points[reverse?k:j]; const auto& b=ring.points[reverse?j:k];
                    const Vec3d p(unscaled<double>(a.x()),unscaled<double>(a.y()),low);
                    const Vec3d q(unscaled<double>(b.x()),unscaled<double>(b.y()),low);
                    Vec3d r=q,t=p; r.z()=t.z()=high;
                    add(p,q,r);add(p,r,t);
                }
            };
            auto cap=[&](const ExPolygons& exposed,double z,bool top) {
                for(const auto& poly:exposed) {
                    size_t n=poly.contour.points.size();
                    for(const auto& h:poly.holes)n+=h.points.size();
                    if(n>max_layer_vertices || n>max_work_vertices-work) {valid=false;return;}
                    work+=n;
                    const auto points=triangulate_expolygon_2d(poly);
                    if(points.empty() || points.size()%3) {valid=false;return;}
                    double represented_area=0.;
                    for(size_t j=0;valid && j+2<points.size();j+=3) {
                        const auto& a=points[j]; const auto& b=points[j+1]; const auto& c=points[j+2];
                        const double cross=(b.x()-a.x())*(c.y()-a.y())-(b.y()-a.y())*(c.x()-a.x());
                        if (std::abs(cross)<1e-15) continue;
                        represented_area+=.5*std::abs(cross);
                        Vec3d p(a.x(),a.y(),z),q(b.x(),b.y(),z),r(c.x(),c.y(),z);
                        if ((cross>0.)!=top) std::swap(q,r);
                        add(p,q,r);
                    }
                    const double expected_area=poly.area()*area_scale;
                    if (!valid || std::abs(represented_area-expected_area)>std::max(1e-6,expected_area*1e-5)) {valid=false;return;}
                }
            };
            for(size_t i=0;valid && i<slabs.size();++i) {
                const auto& slab=slabs[i];
                for(const auto& poly:slab.polys) {
                    side(poly.contour,slab.low,slab.high,false);
                    for(const auto& h:poly.holes)side(h,slab.low,slab.high,true);
                }
                if(!valid)break;
                const auto bottom=i==0?slab.polys:diff_ex(slab.polys,slabs[i-1].polys);
                cap(bottom,slab.low,false);
                if(!valid)break;
                const auto top=i+1==slabs.size()?slab.polys:diff_ex(slab.polys,slabs[i+1].polys);
                cap(top,slab.high,true);
            }
            if(!valid || triangles.empty()) {report.volumes_limited=true;continue;}
            report.volume_triangle_count+=triangles.size()/3;
            ++report.volume_components;
            report.findings[group_id].volume_triangles=std::move(triangles);
        }
    }
    // Bound display geometry without changing the connectivity result or
    // drawing partial rings. Largest enclosed components retain priority.
    size_t vertices=0;
    report.outlines_limited=report.enclosed_components>report.findings.size();
    for (auto& finding:report.findings) {
        size_t count=finding.peak_section.contour.points.size();
        for (const auto& h:finding.peak_section.holes) count+=h.points.size();
        if (count<3 || count>100000-vertices) {
            finding.peak_section=ExPolygon{};
            report.outlines_limited=true;
        } else { vertices+=count; ++report.outline_sections; }
    }
    report.evaluated=true;
    return report;
}

ExPolygons SLAPrint::island_layer_polygons(size_t i, double min_area_mm2) const
{
    if (!exposure_stack_ready() || i >= m_printer_input.size())
        return {};
    if (!std::isfinite(min_area_mm2) || min_area_mm2 < 0.)
        throw SlicingError("Invalid SLA island area threshold.");
    const auto &layer = m_printer_input[i];
    if (layer.slices().empty()) return {};
    const double bottom = unscaled<double>(layer.level()) - layer.slices().front().get().layer_height();
    if (i == 0 && bottom <= 1e-5) return {};
    const bool contiguous = i > 0 &&
        std::abs(unscaled<double>(m_printer_input[i-1].level()) - bottom) <= 1e-5;
    const ExPolygons empty;
    ExPolygons geometry;
    find_sla_layer_islands(layer.transformed_slices(),
        contiguous ? m_printer_input[i-1].transformed_slices() : empty, min_area_mm2, &geometry);
    return geometry;
}

SLAIslandSupportPlan SLAPrint::island_support_plan(double min_area_mm2,size_t max_contacts_per_region,double xy_spacing_mm,
    std::optional<size_t> weak_layer,double weak_ratio,std::optional<size_t> island_layer,const std::vector<size_t>& island_layers) const
{
    // Work in the exact merged exposure regions, not their bounding-box centers.
    // Some disconnected regions contain only support/pad material; these cannot
    // be repaired by inventing a contact on a nearby model.
    if(!max_contacts_per_region||max_contacts_per_region>8||!std::isfinite(xy_spacing_mm)||xy_spacing_mm<.5||xy_spacing_mm>20.)
        throw SlicingError(L("Invalid island contact count or spacing."));
    SLAIslandSupportPlan plan;
    std::vector<size_t> layers;ExPolygons weak_regions;
    if((weak_layer&&island_layer)||(!island_layers.empty()&&(weak_layer||island_layer)))throw SlicingError(L("Choose only one repair scope."));
    if(weak_layer){
        if(!exposure_stack_ready()||*weak_layer>=m_printer_input.size())throw SlicingError(L("Select a valid completed weak contact layer."));
        weak_regions=weak_contact_layer_polygons(*weak_layer,weak_ratio,min_area_mm2);
        weak_regions.erase(std::remove_if(weak_regions.begin(),weak_regions.end(),[&](const ExPolygon& p){return p.area()*SCALING_FACTOR*SCALING_FACTOR<min_area_mm2;}),weak_regions.end());
        plan.regions=weak_regions.size();layers.push_back(*weak_layer);
    }else if(island_layer){
        if(!exposure_stack_ready()||*island_layer>=m_printer_input.size())throw SlicingError(L("Select a valid completed isolated source layer."));
        plan.regions=island_layer_polygons(*island_layer,min_area_mm2).size();layers.push_back(*island_layer);
    }else if(!island_layers.empty()){
        if(!exposure_stack_ready()||island_layers.size()>200||!std::is_sorted(island_layers.begin(),island_layers.end())||std::adjacent_find(island_layers.begin(),island_layers.end())!=island_layers.end()||island_layers.back()>=m_printer_input.size())
            throw SlicingError(L("Select up to 200 unique completed isolated source layers."));
        layers=island_layers;for(size_t layer:layers){const size_t n=island_layer_polygons(layer,min_area_mm2).size();if(n>10000-plan.regions){SLAIslandSupportPlan denied;denied.limited=true;return denied;}plan.regions+=n;}
    }else{
        const auto report=island_report(min_area_mm2);plan.regions=report.disconnected_regions;layers=report.affected_layer_indices;
    }

    struct Target {
        const SLAPrintObject* object;
        sla::SupportPoints local_points;
        size_t added = 0;
    };
    std::vector<Target> targets;
    for (const auto* object : m_objects) {
        if (!object || !object->m_supportdata || !object->config().supports_enable.getBool() ||
            !object->is_step_done(slaposSupportPoints) || !object->model_object() ||
            !object->trafo().matrix().allFinite() ||
            std::abs(object->trafo().linear().determinant()) < 1e-12)
            continue;
        // Preserve manually cleared/edited points verbatim when preparing the
        // combined plan; for automatic objects preserve current generated tips.
        auto points = object->model_object()->sla_points_status == sla::PointsStatus::UserModified
            ? object->transformed_support_points() : object->get_support_points();
        targets.push_back({object, std::move(points), 0});
    }

    if(targets.empty()){plan.unresolved_regions=plan.regions;return plan;}
    constexpr size_t max_triangles=1000000,max_candidates=500000,max_rays=250000,max_comparisons=8000000,max_new_points=10000;
    size_t triangle_work=0,candidate_work=0,ray_work=0,comparison_work=0,coverage_work=0,instance_work=0;
    auto limited=[&] {
        // Never offer a partially prepared plan after exhausting a budget.
        SLAIslandSupportPlan result;result.regions=plan.regions;result.unresolved_regions=plan.regions;result.limited=true;return result;
    };
    const double spacing2=xy_spacing_mm*xy_spacing_mm;
    for(size_t layer:layers) {
        const auto regions=weak_layer?std::move(weak_regions):island_layer_polygons(layer,min_area_mm2);
        for(const auto& region:regions) {
            const double area_mm2=region.area()*SCALING_FACTOR*SCALING_FACTOR;
            if(!std::isfinite(area_mm2)||area_mm2<=0.)continue;
            const size_t goal=size_t(std::clamp(std::ceil(area_mm2/spacing2),1.,double(max_contacts_per_region)));
            plan.requested_contacts+=goal;
            size_t polygon_vertices=region.contour.size();
            for(const auto& h:region.holes)polygon_vertices+=h.size();
            if(polygon_vertices>100000||polygon_vertices>max_triangles-triangle_work)return limited();
            const auto triangles=triangulate_expolygon_2d(region);
            if(triangles.size()/3>max_triangles-triangle_work)return limited();
            triangle_work+=triangles.size()/3;
            // Preserve the original largest-centroid preference, then sample
            // deterministic inset barycentric points on real triangles. This
            // covers narrow or elongated regions without using their box center.
            struct Sample {Vec2d point;double area;size_t index;};
            std::vector<Sample> samples;samples.reserve(triangles.size()/3);
            for(size_t i=0;i+2<triangles.size();i+=3){
                const auto& a=triangles[i];const auto& b=triangles[i+1];const auto& c=triangles[i+2];
                const Vec2d ab=b-a,ac=c-a;
                const double area=std::abs(ab.x()*ac.y()-ab.y()*ac.x());
                if(std::isfinite(area)&&area>0.)samples.push_back({(a+b+c)/3.,area,i});
            }
            const size_t n=std::min(samples.size(),size_t(64));
            std::partial_sort(samples.begin(),samples.begin()+n,samples.end(),[](const Sample& a,const Sample& b){
                return a.area>b.area||(a.area==b.area&&a.index<b.index);
            });
            std::vector<Vec2d> candidates;candidates.reserve(256);
            for(size_t i=0;i<n;++i)candidates.push_back(samples[i].point);
            const std::array<std::array<double,3>,9> weights={{{.65,.175,.175},{.175,.65,.175},{.175,.175,.65},
                {.45,.45,.10},{.45,.10,.45},{.10,.45,.45},{.8,.1,.1},{.1,.8,.1},{.1,.1,.8}}};
            // Interleave across triangles instead of exhausting the first
            // large facet: keep the finite candidate budget geographically broad.
            for(const auto& w:weights)for(size_t i=0;i<n&&candidates.size()<256;++i){
                const size_t j=samples[i].index;
                candidates.emplace_back(w[0]*triangles[j]+w[1]*triangles[j+1]+w[2]*triangles[j+2]);
            }
            std::vector<bool> used(candidates.size(),false);
            std::vector<Vec2d> accepted;
            while(accepted.size()<goal) {
                size_t choice=candidates.size();
                double best=-1.;
                for(size_t i=0;i<candidates.size();++i) {
                    if(used[i])continue;
                    if(accepted.empty()){choice=i;break;}
                    double d=std::numeric_limits<double>::infinity();
                    for(const auto& p:accepted){if(coverage_work>=8000000)return limited();++coverage_work;d=std::min(d,(candidates[i]-p).squaredNorm());}
                    if(d>=spacing2&&d>best){choice=i;best=d;}
                }
                if(choice==candidates.size())break;
                used[choice]=true;
                if(candidate_work>=max_candidates)return limited();++candidate_work;
                const Vec2d xy=candidates[choice];
                if(!xy.allFinite()||!region.contains(Point(scaled(xy.x()),scaled(xy.y())),false))continue;
                bool added=false;
                for(const auto& wrapper:m_printer_input[layer].slices()) {
                    const auto& record=wrapper.get();
                    const auto* po=record.print_obj();
                    auto target=std::find_if(targets.begin(),targets.end(),[po](const Target& t){return t.object==po;});
                    if(target==targets.end()||record.get_slice(soModel).empty())continue;
                    const double z=record.slice_level(),height=record.layer_height();
                    if(!std::isfinite(z)||!(height>0.)||!std::isfinite(height))continue;
                    const double radius=.5*sla_support_head_front_diameter(po->config());
                    if(!(radius>0.)||!std::isfinite(radius))continue;
                    for(const auto& inst:po->instances()){
                        if(instance_work>=2000000)return limited();++instance_work;
                        const auto pose=Geometry::assemble_transform(
                            Vec3d(unscaled<double>(inst.shift.x()),unscaled<double>(inst.shift.y()),0.),
                            double(inst.rotation)*Vec3d::UnitZ(),Vec3d::Ones(),
                            po->is_left_handed()?Vec3d(-1.,1.,1.):Vec3d::Ones());
                        const Vec3d local=pose.inverse()*Vec3d(xy.x(),xy.y(),z);
                        const Point p(scaled(local.x()),scaled(local.y()));
                        const auto& model_slice=record.get_slice(soModel);
                        if(std::none_of(model_slice.begin(),model_slice.end(),[&](const ExPolygon& poly){return poly.contains(p,false);}))continue;
                        if(ray_work>=max_rays)return limited();++ray_work;
                        const Vec3d start(local.x(),local.y(),z-height-.001);
                        const auto hit=po->m_supportdata->emesh.query_ray_hit(start,Vec3d::UnitZ());
                        // Preserve the original true, entering underside hit
                        // and near-layer slab constraints for every contact.
                        if(!hit.is_valid()||!hit.is_hit()||hit.is_inside()||hit.normal().z()>=-.05||hit.distance()>height+.002)continue;
                        const Vec3d pos=hit.position();if(!pos.allFinite())continue;
                        bool duplicate=false;
                        for(const auto& point:target->local_points){
                            if(comparison_work>=max_comparisons)return limited();++comparison_work;
                            const double spacing=std::max(.05,radius+double(point.head_front_radius));
                            if((point.pos.cast<double>()-pos).squaredNorm()<spacing*spacing){duplicate=true;break;}
                        }
                        if(duplicate)continue;
                        if(plan.added_points>=max_new_points)return limited();
                        target->local_points.emplace_back(pos.cast<float>(),float(radius),!weak_layer.has_value());
                        ++target->added;++plan.added_points;accepted.push_back(xy);added=true;break;
                    }
                    if(added)break;
                }
            }
            if(!accepted.empty())++plan.proposed_regions;
            if(accepted.size()==goal)++plan.fully_sampled_regions;
        }
    }
    plan.unresolved_regions = plan.regions - plan.proposed_regions;
    for (auto& target : targets) {
        if (!target.added) continue;
        const auto* object = target.object;
        const auto* model = object->model_object();
        const Transform3f inverse = object->trafo().inverse().cast<float>();
        // Do not round-trip original manually edited points through a float
        // transform; copy their original coordinates exactly.
        sla::SupportPoints points;
        const size_t old_count = target.local_points.size() - target.added;
        size_t first = 0;
        if (model->sla_points_status == sla::PointsStatus::UserModified) {
            points = model->sla_support_points;
            first = old_count;
        }
        points.reserve(target.local_points.size());
        for (size_t i = first; i < target.local_points.size(); ++i) {
            auto point = target.local_points[i];
            point.pos = inverse * point.pos;
            points.push_back(point);
        }
        plan.edits.push_back({model->id(), std::move(points), target.added});
    }
    return plan;
}

TriangleMesh SLAGeometryComponents::combined(bool include_model, bool include_supports, bool include_pad) const
{
    TriangleMesh result;
    if (include_model && !model.empty()) result.merge(model);
    if (include_supports && !supports.empty()) result.merge(supports);
    if (include_pad && !pad.empty()) result.merge(pad);
    return result;
}

namespace {
SLAGeometryComponents sla_instance_geometry(const SLAPrintObject& object,const SLAPrintObject::Instance& instance)
{
    // Preserve the exact existing geometry export frame: shared XY instance
    // transform and one common bed-relative Z translation for all components.
    const auto transform = Geometry::assemble_transform(
        Vec3d(unscaled<double>(instance.shift.x()), unscaled<double>(instance.shift.y()), 0.),
        double(instance.rotation) * Vec3d::UnitZ(), Vec3d::Ones(),
        object.is_left_handed() ? Vec3d(-1., 1., 1.) : Vec3d::Ones());
    SLAGeometryComponents result{object.get_mesh_to_print(),object.support_mesh(),object.pad_mesh()};
    result.model.transform(transform,object.is_left_handed());
    if(!result.supports.empty())result.supports.transform(transform,object.is_left_handed());
    if(!result.pad.empty())result.pad.transform(transform,object.is_left_handed());
    double zmin=result.model.bounding_box().min.z();
    if(!result.supports.empty())zmin=std::min(zmin,double(result.supports.bounding_box().min.z()));
    if(!result.pad.empty())zmin=std::min(zmin,double(result.pad.bounding_box().min.z()));
    result.model.translate(0.f,0.f,float(-zmin));
    if(!result.supports.empty())result.supports.translate(0.f,0.f,float(-zmin));
    if(!result.pad.empty())result.pad.translate(0.f,0.f,float(-zmin));
    return result;
}
}

std::optional<Transform3d> SLAPrint::cross_mini_local_to_plate(ObjectID object_id,size_t instance_id) const
{
    const auto* object=get_print_object_by_model_object_id(object_id);
    if(!object||object->instances().size()!=1||object->instances().front().instance_id.id!=instance_id||
        !object->is_step_done(slaposDrillHoles)||object->get_mesh_to_print().empty()||object->get_slice_index().empty())return {};
    const auto& instance=object->instances().front();
    auto transform=Geometry::assemble_transform(
        Vec3d(unscaled<double>(instance.shift.x()),unscaled<double>(instance.shift.y()),0.),
        double(instance.rotation)*Vec3d::UnitZ(),Vec3d::Ones(),object->is_left_handed()?Vec3d(-1.,1.,1.):Vec3d::Ones());
    double zmin=object->get_mesh_to_print().bounding_box().min.z();
    for(const auto* mesh:{&object->support_mesh(),&object->pad_mesh()})if(!mesh->empty())zmin=std::min(zmin,double(mesh->bounding_box().min.z()));
    const auto& first=object->get_slice_index().front();
    const double actual_ground=unscaled<double>(first.print_level())-double(first.layer_height());
    // Geometry export and physical exposure must agree on the Z origin.
    // Never silently shift a persisted link at slicing time.
    if(!std::isfinite(zmin)||!std::isfinite(actual_ground)||std::abs(zmin-actual_ground)>.001)return {};
    transform.translation().z()-=float(zmin);
    Transform3d local=transform*object->trafo();
    if(!local.matrix().allFinite()||std::abs(local.linear().determinant())<1.e-12)return {};
    return local;
}

std::vector<TriangleMesh> SLAPrint::cross_mini_plate_solids(std::vector<std::pair<size_t,size_t>>* owners) const
{
    if(owners)owners->clear();
    std::vector<TriangleMesh> solids;std::vector<sla::MiniSupportPlan> plans;
    bool any=false;
    for(const auto* object:m_objects)if(object&&!object->config().support_cross_mini_links.value.empty())any=true;
    if(!any)return solids;
    if(m_objects.size()>64)throw SlicingError(L("Cross-model support plate exceeds the verified geometry limit."));
    std::map<std::string,size_t> identities;
    for(const auto* object:m_model.objects)if(object){
        const auto* id=object->config.get().option<ConfigOptionString>("support_cross_mini_identity");
        if(id&&!id->value.empty()){
            if(!sla::valid_cross_mini_identity(id->value))throw SlicingError(L("Invalid cross-model support identity."));
            ++identities[id->value];
        }
    }
    for(const auto* source:m_objects)if(source&&!source->config().support_cross_mini_links.value.empty()){
        const auto& identity=source->config().support_cross_mini_identity.value;
        std::vector<sla::CrossMiniSavedLink> links;
        if(!source->model_object()||source->instances().size()!=1||!sla::valid_cross_mini_identity(identity)||
           identities[identity]!=1||!sla::parse_cross_mini_links(source->config().support_cross_mini_links.value,links)||
           links.size()>64-solids.size())throw SlicingError(L("Invalid or ambiguous saved cross-model support source."));
        const auto uid=source->instances().front().instance_id.id;
        const auto upper_transform=cross_mini_local_to_plate(source->model_object()->id(),uid);
        if(!upper_transform)throw SlicingError(L("Cross-model support source geometry does not match its actual print layers."));
        for(const auto& link:links){
            const SLAPrintObject* target=nullptr;size_t matches=0;
            for(const auto* object:m_objects)if(object&&object!=source&&object->config().support_cross_mini_identity.value==link.lower_identity){target=object;++matches;}
            if(identities[link.lower_identity]!=1||matches!=1||!target||!target->model_object()||target->instances().size()!=1)
                throw SlicingError(L("Cross-model support target missing, duplicated, or on another plate."));
            const auto lid=target->instances().front().instance_id.id;
            const auto lower_transform=cross_mini_local_to_plate(target->model_object()->id(),lid);
            if(!lower_transform)throw SlicingError(L("Cross-model support target geometry does not match its actual print layers."));
            auto request=link.request;request.upper=(*upper_transform)*link.request.upper;
            const sla::CrossMiniExactRequest exact{lid,(*lower_transform)*link.lower_local};
            const auto review=review_cross_mini_candidates(source->model_object()->id(),uid,request,2.,1,&exact);
            if(!review.review.evaluated||review.review.candidates.size()!=1)
                throw SlicingError(L("Cross-model support contact or clearance changed. Review or remove the saved link."));
            const auto& plan=review.review.candidates.front().plan;
            if(std::any_of(plans.begin(),plans.end(),[&](const auto& old){return !sla::mini_support_pair_clear(old,plan,.03);}))
                throw SlicingError(L("Saved cross-model supports intersect or lack clearance."));
            auto solid=sla::make_cross_mini_solid(plan);
            if(solid.empty())throw SlicingError(L("Cross-model support failed closed-solid validation."));
            plans.push_back(plan);solids.push_back(std::move(solid));
            if(owners)owners->emplace_back(source->model_object()->id().id,target->model_object()->id().id);
        }
    }
    return solids;
}

SLACrossMiniAudit SLAPrint::review_cross_mini_candidates(ObjectID selected_object,size_t selected_instance,
    const sla::MiniSupportRequest& dimensions,double spacing,size_t limit,const sla::CrossMiniExactRequest* exact) const
{
    SLACrossMiniAudit out;
    if(!selected_instance||!sla::valid_mini_support_request(dimensions))return out;
    size_t upper=0,found=0,model_faces=0,model_vertices=0,other_faces=0,other_vertices=0;
    std::vector<SLAGeometryComponents> geometry;geometry.reserve(64);
    auto ready=[](const SLAPrintObject& object){
        if(!object.model_object()||!object.is_step_done(slaposDrillHoles)||object.get_mesh_to_print().empty()||
           (object.config().hollowing_enable.value&&(&object.get_mesh_to_print()==&object.transformed_mesh())))return false;
        if(object.config().supports_enable.value&&(!object.is_step_done(slaposSupportTree)||object.support_mesh().empty()))return false;
        if(object.config().pad_enable.value&&(!object.is_step_done(slaposPad)||object.pad_mesh().empty()))return false;
        return true;
    };
    for(const auto* object:m_objects)if(object)out.review.instances+=object->instances().size();
    if(out.review.instances<2)return out;
    if(out.review.instances>64){out.review.limited=true;return out;}
    for(const auto* object:m_objects)if(object){
        if(!ready(*object)){out.review.unavailable+=object->instances().size();return out;}
        for(const auto& instance:object->instances()){
            const auto& model=object->get_mesh_to_print();const auto& support=object->support_mesh();const auto& pad=object->pad_mesh();
            const auto of=support.its.indices.size()+pad.its.indices.size(),ov=support.its.vertices.size()+pad.its.vertices.size();
            if(model.its.indices.size()>250000-model_faces||model.its.vertices.size()>500000-model_vertices||
                of>1000000-other_faces||ov>1000000-other_vertices){out.review.limited=true;return out;}
            model_faces+=model.its.indices.size();model_vertices+=model.its.vertices.size();other_faces+=of;other_vertices+=ov;
            if(object->model_object()->id()==selected_object&&instance.instance_id.id==selected_instance){
                upper=geometry.size();++found;
                auto transform=Geometry::assemble_transform(Vec3d(unscaled<double>(instance.shift.x()),unscaled<double>(instance.shift.y()),0.),
                    double(instance.rotation)*Vec3d::UnitZ(),Vec3d::Ones(),object->is_left_handed()?Vec3d(-1.,1.,1.):Vec3d::Ones());
                double zmin=model.bounding_box().min.z();
                for(const auto* m:{&support,&pad})if(!m->empty())zmin=std::min(zmin,double(m->bounding_box().min.z()));
                if(!std::isfinite(zmin)||!transform.matrix().allFinite()||std::abs(transform.linear().determinant())<1.e-12){++out.review.unavailable;return out;}
                transform.translation().z()-=float(zmin);out.plate_to_selected=transform.inverse();
                out.selected_support_stamp=object->is_step_done(slaposSupportTree)?object->step_state_with_timestamp(slaposSupportTree).timestamp:0;
            }
            out.labels.emplace_back(instance.instance_id.id,object->model_object()->name+" #"+std::to_string(instance.instance_id.id));
            geometry.push_back(sla_instance_geometry(*object,instance));
        }
    }
    if(found!=1||geometry.size()!=out.labels.size())return out;
    std::vector<sla::CrossMiniInstanceView> views;views.reserve(geometry.size());
    for(size_t i=0;i<geometry.size();++i)views.push_back({out.labels[i].first,&geometry[i].model.its,&geometry[i].supports.its,&geometry[i].pad.its});
    out.review=sla::find_cross_instance_mini_candidates(views,upper,dimensions,spacing,limit,exact);
    return out;
}

SLABorePlateReview SLAPrint::review_bore_plate_obstacles(ObjectID selected_object,size_t selected_instance,
    const SLACavityWallRayReview& center,const SLACavityBoreReview& bore) const
{
    SLABorePlateReview out;
    if(!center.valid||!bore.valid||!selected_instance)return out;
    const SLAPrintObject* chosen=get_print_object_by_model_object_id(selected_object);
    if(!chosen)return out;
    const auto it=std::find_if(chosen->instances().begin(),chosen->instances().end(),[&](const auto& i){return i.instance_id.id==selected_instance;});
    if(it==chosen->instances().end())return out;
    auto ready=[](const SLAPrintObject& object){
        if(!object.is_step_done(slaposDrillHoles)||object.get_mesh_to_print().empty()||
           (object.config().hollowing_enable.value&&(&object.get_mesh_to_print()==&object.transformed_mesh())))return false;
        if(object.config().supports_enable.value&&(!object.is_step_done(slaposSupportTree)||object.support_mesh().empty()))return false;
        if(object.config().pad_enable.value&&(!object.is_step_done(slaposPad)||object.pad_mesh().empty()))return false;
        return true;
    };
    if(!ready(*chosen))return out;
    // Exactly the same common physical bed frame as native geometry export.
    const auto tr=Geometry::assemble_transform(Vec3d(unscaled<double>(it->shift.x()),unscaled<double>(it->shift.y()),0.),
        double(it->rotation)*Vec3d::UnitZ(),Vec3d::Ones(),chosen->is_left_handed()?Vec3d(-1.,1.,1.):Vec3d::Ones());
    double zmin=chosen->get_mesh_to_print().bounding_box().min.z();
    for(const auto* mesh:{&chosen->support_mesh(),&chosen->pad_mesh()})if(!mesh->empty())zmin=std::min(zmin,double(mesh->bounding_box().min.z()));
    if(!std::isfinite(zmin))return out;
    SLACavityWallRayReview world=center;world.entry=tr*center.entry;world.entry.z()-=zmin;world.exit=tr*center.exit;world.exit.z()-=zmin;
    world.inward_axis=tr.linear()*center.inward_axis;world.outward_normal=tr.linear()*center.outward_normal;
    if(!world.entry.allFinite()||!world.inward_axis.allFinite()||std::abs(world.inward_axis.norm()-1.)>1.e-6)return out;
    for(const auto* object:m_objects)if(object)for(const auto& instance:object->instances())
        if(object!=chosen||instance.instance_id.id!=selected_instance)++out.other_instances;
    if(out.other_instances>64){out.limited=true;return out;}
    out.evaluated=true;size_t source_faces=0,source_vertices=0;
    for(const auto* object:m_objects)if(object)for(const auto& instance:object->instances()){
        if(object==chosen&&instance.instance_id.id==selected_instance)continue;
        if(!ready(*object)){++out.unavailable_instances;continue;}
        const std::array<const TriangleMesh*,3> raw={&object->get_mesh_to_print(),&object->support_mesh(),&object->pad_mesh()};
        size_t faces=0,vertices=0;bool bad=false;
        for(const auto* mesh:raw){
            if(mesh->its.indices.size()>500000-faces||mesh->its.vertices.size()>1000000-vertices){bad=true;break;}
            faces+=mesh->its.indices.size();vertices+=mesh->its.vertices.size();
        }
        if(bad||faces>500000-source_faces||vertices>1000000-source_vertices){out.limited=true;++out.unavailable_instances;continue;}
        source_faces+=faces;source_vertices+=vertices;
        const auto transformed=sla_instance_geometry(*object,instance);
        const std::array<const TriangleMesh*,3> parts={&transformed.model,&transformed.supports,&transformed.pad};
        for(int kind=0;kind<3;++kind){
            if(parts[size_t(kind)]->empty())continue;
            const auto result=review_sla_bore_clearance(world,bore,true,parts[size_t(kind)],false,nullptr);
            const auto obstacle=result.support;++out.checked_components;out.limited|=obstacle.limited;
            if(result.evaluated&&obstacle.status==SLABoreObstacleStatus::Separated)++out.separated_components;
            else if(result.evaluated&&obstacle.status==SLABoreObstacleStatus::EnvelopeOverlap)++out.obstructed_components;
            else ++out.unverified_components;
            if(obstacle.status!=SLABoreObstacleStatus::Separated)out.findings.push_back({instance.instance_id.id,kind,obstacle});
        }
    }
    out.clear=!out.limited&&!out.unavailable_instances&&!out.unverified_components&&!out.obstructed_components;
    return out;
}

SLASharedBoreReview SLAPrint::review_shared_cavity_bore(ObjectID selected_object,size_t selected_instance,size_t component,size_t layer,double diameter_mm,const ModelObject* authoritative_source) const
{
    SLASharedBoreReview out;
    if(!component||!selected_instance||!std::isfinite(diameter_mm)||diameter_mm<.5||diameter_mm>30.)return out;
    const auto* object=get_print_object_by_model_object_id(selected_object);
    if(!object||!object->model_object()||!object->is_step_done(slaposObjectSlice))return out;
    const ModelObject* source=authoritative_source?authoritative_source:object->model_object();
    if(source->id()!=selected_object||source->sla_drain_holes!=object->model_object()->sla_drain_holes)return out;
    const auto selected=std::find_if(source->instances.begin(),source->instances.end(),[&](const auto* i){return i&&i->id().id==selected_instance;});
    if(selected==source->instances.end())return out;
    out.source_instances=source->instances.size();if(out.source_instances>64){out.limited=true;return out;}
    const auto report=object->cavity_report(500000,false,0,0.,component,layer,diameter_mm);
    const auto& center=report.selected_cavity_wall_ray;const auto& bore=report.selected_cavity_bore;const auto& solid=report.selected_cavity_bore_solid;
    if(!report.evaluated||!center.valid||!center.axis_eligible||!bore.valid||!solid.valid||!solid.inner_cap_clear||!solid.outer_cap_clear)return out;
    const auto& tr=object->trafo();if(!tr.matrix().allFinite()||std::abs(tr.linear().determinant())<1.e-12)return out;
    const Vec3d local_position=tr.inverse()*center.entry;const Vec3d local_axis=(tr.linear().transpose()*center.inward_axis).normalized();
    const Transform3f tf=tr.cast<float>();
    if(!local_position.allFinite()||!local_axis.allFinite()||!tf.matrix().allFinite()||std::abs(tf.linear().determinant())<1.e-12f)return out;
    const Vec3f pos=tf*local_position.cast<float>(),normal=(tf.linear().inverse().transpose()*local_axis.cast<float>()).normalized();
    if(!pos.allFinite()||!normal.allFinite()||(pos.cast<double>()-center.entry).norm()>.002||normal.cast<double>().dot(center.inward_axis)<.99999)return out;
    sla::DrainHole physical(pos,normal,float(diameter_mm*.5),float(bore.required_depth_mm));
    const sla::IndexedMesh original(object->transformed_mesh());const double extension=float(sla::drain_hole_entry_extension(original,physical));
    if(!std::isfinite(extension)||extension<.1||extension>50.||extension+.002<bore.outer_extension_mm)return out;
    auto extended=bore;extended.outer_extension_mm=extension;
    const auto extended_solid=review_sla_bore_solid(object->get_mesh_to_print(),center,extended);
    if(!extended_solid.valid||!extended_solid.outer_cap_clear||!extended_solid.inner_cap_clear||
       std::abs(extended_solid.circumscribed_material_mm3-solid.circumscribed_material_mm3)>.02)return out;
    const auto common=review_sla_bore_clearance(center,extended,object->config().supports_enable.value,
        object->is_step_done(slaposSupportTree)?&object->support_mesh():nullptr,object->config().pad_enable.value,
        object->is_step_done(slaposPad)?&object->pad_mesh():nullptr);
    const auto base=(*selected)->get_matrix();if(!base.matrix().allFinite()||std::abs(base.linear().determinant())<1.e-12)return out;
    out.evaluated=true;out.actual_outer_extension_mm=extension;
    for(const auto* instance:source->instances){
        SLASharedBoreFinding finding;if(!instance){++out.excluded_instances;out.findings.push_back(finding);continue;}finding.instance_id=instance->id().id;
        const auto included=std::find_if(object->instances().begin(),object->instances().end(),[&](const auto& i){return i.instance_id.id==finding.instance_id;});
        if(included==object->instances().end()){++out.excluded_instances;out.findings.push_back(finding);continue;}
        finding.included=true;++out.included_instances;
        const auto tf_instance=instance->get_matrix();const Eigen::Matrix3d rel=tf_instance.linear()*base.linear().inverse();
        // A single object-local hole can be shared only by instances with
        // the same physical scale, mirror and non-Z orientation. Translation
        // and rotation about the common print Z are permitted.
        if(!tf_instance.matrix().allFinite()||!rel.allFinite()||std::abs(rel.determinant()-1.)>1.e-6||
           !(rel.transpose()*rel).isApprox(Eigen::Matrix3d::Identity(),1.e-6)||(rel*Vec3d::UnitZ()-Vec3d::UnitZ()).norm()>1.e-6){
            ++out.incompatible_instances;out.findings.push_back(finding);continue;
        }
        finding.compatible=true;
        if(common.evaluated&&common.clear){
            const auto peers=review_bore_plate_obstacles(selected_object,finding.instance_id,center,extended);
            finding.checked=peers.evaluated;finding.clear=peers.evaluated&&peers.clear;
            finding.obstacles=peers.obstructed_components;finding.unverified=peers.unverified_components+peers.unavailable_instances;
            out.limited|=peers.limited;if(finding.checked)++out.checked_instances;if(finding.clear)++out.clear_instances;
        }else finding.unverified=1;
        out.findings.push_back(finding);
    }
    out.all_clear=!out.limited&&!out.excluded_instances&&!out.incompatible_instances&&out.checked_instances==out.source_instances&&out.clear_instances==out.source_instances;
    return out;
}

SLABorePlacementPlan SLAPrint::prepare_cavity_bore_placement(ObjectID selected_object,size_t selected_instance,size_t component,size_t layer,double diameter_mm,const ModelObject* authoritative_source) const
{
    SLABorePlacementPlan plan;
    if(!component||!selected_instance||!std::isfinite(diameter_mm)||diameter_mm<.5||diameter_mm>30.)return plan;
    const auto* object=get_print_object_by_model_object_id(selected_object);
    if(!object||!object->model_object()||!object->is_step_done(slaposObjectSlice))return plan;
    const ModelObject* source_model=authoritative_source?authoritative_source:object->model_object();
    if(source_model->id()!=selected_object||source_model->instances.empty()||source_model->instances.size()!=object->instances().size()||
       source_model->instances.size()>64||source_model->sla_drain_holes!=object->model_object()->sla_drain_holes)return plan;
    const auto chosen=std::find_if(object->instances().begin(),object->instances().end(),[&](const auto& i){return i.instance_id.id==selected_instance;});
    const auto source_chosen=std::find_if(source_model->instances.begin(),source_model->instances.end(),[&](const auto* i){return i&&i->id().id==selected_instance;});
    if(chosen==object->instances().end()||source_chosen==source_model->instances.end())return plan;
    // A saved object-level hole affects every copy. Exclude an edit entirely
    // unless every source instance is present and the actual extended joint
    // obstacle review clears the whole group.
    if(source_model->instances.size()>1){
        const auto shared=review_shared_cavity_bore(selected_object,selected_instance,component,layer,diameter_mm,source_model);
        if(!shared.evaluated||!shared.all_clear)return plan;
    }
    // Recompute against the current slice, not an earlier GUI preview.
    const auto report=object->cavity_report(500000,false,0,0.,component,layer,diameter_mm);
    const auto& center=report.selected_cavity_wall_ray;const auto& bore=report.selected_cavity_bore;
    const auto& solid=report.selected_cavity_bore_solid;
    if(!report.evaluated||!center.valid||!center.axis_eligible||!bore.valid||!solid.valid||!solid.inner_cap_clear||!solid.outer_cap_clear||
       !report.selected_cavity_bore_clearance.evaluated||!report.selected_cavity_bore_clearance.clear)return plan;
    const auto& tr=object->trafo();
    if(!tr.matrix().allFinite()||std::abs(tr.linear().determinant())<1.e-12)return plan;
    Vec3d local_axis=tr.linear().transpose()*center.inward_axis;
    const Vec3d local_pos=tr.inverse()*center.entry;
    if(!local_pos.allFinite()||!local_axis.allFinite()||local_axis.squaredNorm()<1.e-12)return plan;
    local_axis.normalize();
    sla::DrainHole hole(local_pos.cast<float>(),local_axis.cast<float>(),float(diameter_mm*.5),float(bore.required_depth_mm));
    // Validate using the same float transform and extension as native drilling.
    const Transform3f tf=tr.cast<float>();if(!tf.matrix().allFinite()||std::abs(tf.linear().determinant())<1.e-12f)return plan;
    const Vec3f normal=(tf.linear().inverse().transpose()*hole.normal).normalized();
    const Vec3f pos=tf*hole.pos;
    if(!normal.allFinite()||!pos.allFinite()||(pos.cast<double>()-center.entry).norm()>.002||normal.cast<double>().dot(center.inward_axis)<.99999)return plan;
    sla::DrainHole physical(pos,normal,hole.radius,hole.height);
    const sla::IndexedMesh source(object->transformed_mesh());
    const double extension=float(sla::drain_hole_entry_extension(source,physical));
    if(!std::isfinite(extension)||extension<.1||extension>50.||extension+.002<bore.outer_extension_mm)return plan;
    auto extended=bore;extended.outer_extension_mm=extension;
    const auto extended_solid=review_sla_bore_solid(object->get_mesh_to_print(),center,extended);
    if(!extended_solid.valid||!extended_solid.outer_cap_clear||!extended_solid.inner_cap_clear||
       std::abs(extended_solid.circumscribed_material_mm3-solid.circumscribed_material_mm3)>.02)return plan;
    const auto obstacles=review_sla_bore_clearance(center,extended,object->config().supports_enable.value,
        object->is_step_done(slaposSupportTree)?&object->support_mesh():nullptr,object->config().pad_enable.value,
        object->is_step_done(slaposPad)?&object->pad_mesh():nullptr);
    const auto peers=review_bore_plate_obstacles(selected_object,selected_instance,center,extended);
    if(!obstacles.evaluated||!obstacles.clear||!peers.evaluated||!peers.clear)return plan;
    for(const auto& existing:object->model_object()->sla_drain_holes)
        if((tr*existing.pos.cast<double>()-center.entry).squaredNorm()<.25)return plan;
    plan.hole=hole;plan.actual_outer_extension_mm=extension;plan.inner_depth_mm=hole.height;plan.diameter_mm=2.*hole.radius;
    plan.object_id=selected_object.id;plan.instance_id=selected_instance;plan.source_stamp=object->step_state_with_timestamp(slaposObjectSlice).timestamp;
    plan.before_components=report.enclosed_components;plan.before_enclosed_volume_mm3=report.enclosed_volume_mm3;
    plan.shift=chosen->shift;plan.rotation=chosen->rotation;plan.left_handed=object->is_left_handed();
    plan.source_mesh=source_model->raw_mesh().its;
    plan.source_instance_matrix=(*source_chosen)->get_matrix();
    for(const auto* instance:source_model->instances){
        if(!instance)return {};
        const auto id=instance->id().id;const auto native=std::find_if(object->instances().begin(),object->instances().end(),[&](const auto& x){return x.instance_id.id==id;});
        const auto matrix=instance->get_matrix();
        if(native==object->instances().end()||!matrix.matrix().allFinite())return {};
        plan.source_instances.push_back({id,native->shift,native->rotation,matrix});
    }
    if(plan.source_mesh.indices.size()>500000||plan.source_mesh.vertices.size()>1000000||!plan.source_instance_matrix.matrix().allFinite())return {};
    for(const auto& key:object->config().keys())plan.source_config.emplace_back(key,object->config().opt_serialize(key));
    plan.expected_holes=object->model_object()->sla_drain_holes;plan.expected_holes.push_back(hole);plan.hole_index=plan.expected_holes.size();
    plan.valid=true;return plan;
}

SLABorePlacementReview SLAPrint::review_cavity_bore_placement(ObjectID selected_object,size_t selected_instance,const SLABorePlacementPlan& baseline,const ModelObject* authoritative_source) const
{
    SLABorePlacementReview out;
    const auto* object=get_print_object_by_model_object_id(selected_object);
    if(!baseline.valid||baseline.object_id!=selected_object.id||baseline.instance_id!=selected_instance||!object||!object->model_object()||
       baseline.source_instances.empty()||object->instances().size()!=baseline.source_instances.size()||
       object->model_object()->sla_drain_holes!=baseline.expected_holes||object->is_left_handed()!=baseline.left_handed){out.stale=true;return out;}
    const auto chosen=std::find_if(object->instances().begin(),object->instances().end(),[&](const auto& i){return i.instance_id.id==selected_instance;});
    if(chosen==object->instances().end()||chosen->shift!=baseline.shift||chosen->rotation!=baseline.rotation){out.stale=true;return out;}
    if(!object->is_step_done(slaposObjectSlice)||!object->is_step_done(slaposSliceSupports)||object->step_state_with_timestamp(slaposObjectSlice).timestamp==baseline.source_stamp){out.waiting=true;return out;}
    const ModelObject* source_model=authoritative_source?authoritative_source:object->model_object();
    if(source_model->id()!=selected_object||source_model->instances.size()!=baseline.source_instances.size()||source_model->sla_drain_holes!=baseline.expected_holes){out.stale=true;return out;}
    const auto source_chosen=std::find_if(source_model->instances.begin(),source_model->instances.end(),[&](const auto* i){return i&&i->id().id==selected_instance;});
    if(source_chosen==source_model->instances.end()){out.stale=true;return out;}
    for(const auto& saved:baseline.source_instances){
        const auto native=std::find_if(object->instances().begin(),object->instances().end(),[&](const auto& x){return x.instance_id.id==saved.instance_id;});
        const auto current=std::find_if(source_model->instances.begin(),source_model->instances.end(),[&](const auto* x){return x&&x->id().id==saved.instance_id;});
        if(native==object->instances().end()||current==source_model->instances.end()||native->shift!=saved.shift||native->rotation!=saved.rotation){out.stale=true;return out;}
        if(saved.instance_id!=selected_instance){const auto matrix=(*current)->get_matrix();
            if(!matrix.matrix().allFinite()||!matrix.linear().isApprox(saved.source_matrix.linear(),1.e-6)||
                (matrix.translation().head<2>()-saved.source_matrix.translation().head<2>()).norm()>.002){out.stale=true;return out;}}
    }
    out.affected_instances=baseline.source_instances.size();
    const auto actual_mesh=source_model->raw_mesh();
    const auto& actual=actual_mesh.its;const auto& expected=baseline.source_mesh;
    if(actual.indices.size()!=expected.indices.size()||actual.indices.size()>500000||actual.vertices.size()>1000000){BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: source face count changed or limit exceeded";out.stale=true;return out;}
    using Face=std::array<Vec3d,3>;using Key=std::array<int64_t,3>;
    constexpr double tolerance=.002,cell=.004;
    auto physical_faces=[](const indexed_triangle_set& mesh,const Transform3d& matrix,std::vector<Face>& output){
        if(!matrix.matrix().allFinite()||std::abs(matrix.linear().determinant())<1.e-12)return false;
        output.reserve(mesh.indices.size());
        for(const auto& f:mesh.indices){
            if(f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.vertices.size())return false;
            Face points;
            for(int k=0;k<3;++k){points[k]=matrix*mesh.vertices[size_t(f[k])].cast<double>();if(!points[k].allFinite()||points[k].cwiseAbs().maxCoeff()>1.e6)return false;}
            output.push_back(points);
        }
        return true;
    };
    auto key=[=](const Face& face){const Vec3d center=(face[0]+face[1]+face[2])/3.;
        return Key{int64_t(std::floor(center.x()/cell)),int64_t(std::floor(center.y()/cell)),int64_t(std::floor(center.z()/cell))};};
    std::vector<Face> old_faces,new_faces;
    if(!physical_faces(expected,baseline.source_instance_matrix,old_faces)||!physical_faces(actual,(*source_chosen)->get_matrix(),new_faces)){
        BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: physical source triangle extraction failed";out.stale=true;return out;
    }
    // SLA model geometry is normalized relative to its own physical bottom.
    // A confirmed edit can trigger automatic bed placement in the GUI (the
    // source model's absolute Z moves while XY/shape remain unchanged).
    // Normalize only that one measured Z offset and disclose it; never
    // align XY, angle, scale or any individual face.
    auto bottom=[](const std::vector<Face>& faces){double z=std::numeric_limits<double>::infinity();for(const auto& f:faces)for(const auto& v:f)z=std::min(z,v.z());return z;};
    const double old_bottom=bottom(old_faces),new_bottom=bottom(new_faces);
    if(!std::isfinite(old_bottom)||!std::isfinite(new_bottom)){out.stale=true;return out;}
    out.source_bottom_z_delta_mm=new_bottom-old_bottom;
    for(auto& f:old_faces)for(auto& v:f)v.z()-=old_bottom;
    for(auto& f:new_faces)for(auto& v:f)v.z()-=new_bottom;
    BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: measured source model bottom Z before="<<old_bottom<<", after="<<new_bottom<<", delta="<<out.source_bottom_z_delta_mm;
    // Exact floating-point lexicographic sorting is unstable on coplanar
    // triangles with almost equal coordinates. Use bounded centroid buckets
    // only as broad phase, then match all three physical vertices cyclically.
    std::map<Key,std::vector<size_t>> buckets;
    for(size_t i=0;i<new_faces.size();++i)buckets[key(new_faces[i])].push_back(i);
    const double old_volume=std::abs(its_volume(expected))*std::abs(baseline.source_instance_matrix.linear().determinant());
    const double new_volume=std::abs(its_volume(actual))*std::abs(source_model->instances.front()->get_matrix().linear().determinant());
    if(!std::isfinite(old_volume)||!std::isfinite(new_volume)||std::abs(old_volume-new_volume)>std::max(.02,old_volume*1.e-4)){BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: original signed-volume magnitude changed, before="<<old_volume<<", after="<<new_volume;out.stale=true;return out;}
    std::vector<bool> used(new_faces.size(),false);size_t comparisons=0,reversed_faces=0;double maximum=0.;
    for(const Face& face:old_faces){
        const Key k=key(face);size_t match=size_t(-1);double best=std::numeric_limits<double>::infinity();bool reversed=false;
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z){
            const auto it=buckets.find(Key{k[0]+x,k[1]+y,k[2]+z});if(it==buckets.end())continue;
            for(size_t idx:it->second){
                if(++comparisons>4000000){out.limited=true;return out;}
                if(used[idx])continue;const auto& candidate=new_faces[idx];
                for(int reverse=0;reverse<2;++reverse)for(int rotation=0;rotation<3;++rotation){
                    double error=0.;for(int j=0;j<3;++j)error=std::max(error,(face[j]-candidate[(rotation+(reverse?3-j:j))%3]).norm());
                    if(error<=tolerance&&(error<best||(error==best&&reversed&&!reverse))){best=error;match=idx;reversed=reverse!=0;}
                }
            }
        }
        if(match==size_t(-1)){
            const Vec3d old_center=(face[0]+face[1]+face[2])/3.;double nearest=std::numeric_limits<double>::infinity();Vec3d nearest_center=Vec3d::Zero();double nearest_error=std::numeric_limits<double>::infinity();
            // A diagnostic of a fixed small prefix, not an alternative acceptance path.
            for(size_t j=0;j<std::min(size_t(2000),new_faces.size());++j){const auto& f=new_faces[j];const Vec3d center=(f[0]+f[1]+f[2])/3.;const double dist=(center-old_center).norm();if(dist<nearest){nearest=dist;nearest_center=center;nearest_error=std::numeric_limits<double>::infinity();for(int rotation=0;rotation<3;++rotation){double t=0.;for(int k=0;k<3;++k)t=std::max(t,(face[k]-f[(k+rotation)%3]).norm());nearest_error=std::min(nearest_error,t);}}}
            BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: unmatched authoritative physical triangle, source="<<bool(authoritative_source)<<", old centroid="<<old_center.transpose()<<", nearest="<<nearest_center.transpose()<<", center distance="<<nearest<<", oriented vertex error="<<nearest_error;
            out.stale=true;return out;
        }
        used[match]=true;maximum=std::max(maximum,best);if(reversed)++reversed_faces;
    }
    BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: original physical triangle geometry verified, max="<<maximum<<", comparisons="<<comparisons<<", winding changes="<<reversed_faces<<", source volumes="<<old_volume<<"/"<<new_volume;out.source_winding_changes=reversed_faces;
    std::vector<std::pair<std::string,std::string>> config;
    for(const auto& key:object->config().keys())config.emplace_back(key,object->config().opt_serialize(key));
    if(config!=baseline.source_config){BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: native config changed";out.stale=true;return out;}
    const auto cavities=object->cavity_report();
    const auto cores=object->drain_core_report(baseline.hole_index,0,true);
    if(!cavities.evaluated||cavities.limited||!cores.evaluated||cores.limited){BOOST_LOG_TRIVIAL(info)<<"Candidate bore audit: native cavity or core review unavailable";out.limited=cavities.limited||cores.limited;return out;}
    const auto it=std::find_if(cores.holes.begin(),cores.holes.end(),[&](const auto& f){return f.hole_index==baseline.hole_index;});
    if(it==cores.holes.end()||!it->original_shell_layers||it->original_core_mm3<=0.)return out;
    out.evaluated=true;out.hole_index=baseline.hole_index;out.before_components=baseline.before_components;out.after_components=cavities.enclosed_components;
    out.before_enclosed_volume_mm3=baseline.before_enclosed_volume_mm3;out.after_enclosed_volume_mm3=cavities.enclosed_volume_mm3;
    out.original_core_mm3=it->original_core_mm3;out.model_residual_mm3=it->model_residual_mm3;out.support_residual_mm3=it->support_residual_mm3;out.connectivity=it->connectivity;return out;
}

SLAGeometryComponents SLAPrint::geometry_components() const
{
    if (!exposure_stack_ready())
        throw SlicingError(L("Complete SLA slicing before exporting geometry."));
    SLAGeometryComponents result;
    for(const auto* object:m_objects) {
        if(!object||object->get_mesh_to_print().empty())continue;
        for(const auto& instance:object->instances()) {
            auto parts=sla_instance_geometry(*object,instance);
            result.model.merge(parts.model);
            if(!parts.supports.empty())result.supports.merge(parts.supports);
            if(!parts.pad.empty())result.pad.merge(parts.pad);
        }
    }
    for(const auto& solid:cross_mini_plate_solids())result.supports.merge(solid);
    if(result.model.empty())throw SlicingError(L("No printable SLA model geometry."));
    return result;
}


sla::VariableSLAGeometrySnapshot SLAPrint::capture_variable_sla_geometry() const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before planning variable layers."));
    sla::VariableSLAGeometrySnapshot snapshot;
    size_t raw_faces=0,raw_vertices=0;
    auto budget=[&](const indexed_triangle_set& m){
        if(m.indices.size()>1000000||m.indices.size()>2000000-raw_faces||m.vertices.size()>4000000-raw_vertices)
            throw SlicingError("Variable SLA geometry exceeds the triangle budget.");
        raw_faces+=m.indices.size();raw_vertices+=m.vertices.size();
    };
    for(const auto* object:m_objects) {
        throw_if_canceled();
        if(!object||object->instances().empty())continue;
        const auto& shell=object->transformed_mesh();if(shell.empty())continue;
        // Capture the exact real inputs on the caller thread while the completed
        // print is idle. Worker receives only owned copies, never object refs.
        sla::VariableSLAObjectSnapshot data;
        budget(shell.its);data.shell=shell;
        const auto& cavity=object->hollowed_interior_mesh();budget(cavity);data.interior=cavity;
        const auto& support=object->support_mesh();budget(support.its);data.support=support;
        const auto& pad=object->pad_mesh();budget(pad.its);data.pad=pad;
        for(const auto& hole:object->transformed_drainhole_points()){
            TriangleMesh cutter{hole.to_mesh()};budget(cutter.its);data.holes.emplace_back(std::move(cutter));
        }
        data.bed=shell.bounding_box().min.z()-object->get_elevation();
        data.left_handed=object->is_left_handed();
        for(const auto& instance:object->instances())
            data.instances.push_back({Point{instance.shift.x(),instance.shift.y()},double(instance.rotation)});
        data.model_params.closing_radius=float(object->config().slice_closing_radius.value);
        switch(object->config().slicing_mode.value) {
        case SlicingMode::Regular: data.model_params.mode=MeshSlicingParams::SlicingMode::Regular;break;
        case SlicingMode::EvenOdd: data.model_params.mode=MeshSlicingParams::SlicingMode::EvenOdd;break;
        case SlicingMode::CloseHoles: data.model_params.mode=MeshSlicingParams::SlicingMode::Positive;break;
        default:throw SlicingError("Unsupported SLA object slicing mode.");
        }
        snapshot.objects.emplace_back(std::move(data));
    }
    for(auto& solid:cross_mini_plate_solids()){
        throw_if_canceled();if(solid.empty())continue;budget(solid.its);
        snapshot.cross_supports.emplace_back(std::move(solid));
    }
    if(snapshot.objects.empty())throw SlicingError("No actual SLA geometry for variable layer planning.");
    return snapshot;
}

sla::VariableSLAPlan sla::variable_sla_plan_from_snapshot(const sla::VariableSLAGeometrySnapshot& snapshot,
    const sla::VariableSLAOptions& options,const sla::VariableSLAAnalysisControl& control)
{
    auto cancel=[&]{if(control.cancel)control.cancel();};
    auto progress=[&](size_t done,size_t total){if(control.progress)control.progress(sla::VariableSLAProgressPhase::Planning,done,total);};
    const size_t total=snapshot.objects.size()+snapshot.cross_supports.size()+1;
    size_t done=0;progress(done,total);
    std::vector<sla::VariableSLAFacet> facets;std::vector<double> boundaries;double top=0.;
    for(const auto& object:snapshot.objects) {
        cancel();
        const auto& shell=object.shell;
        const double bed=object.bed,shell_top=shell.bounding_box().max.z()-bed;
        auto add=[&](const TriangleMesh& mesh){
            if(mesh.empty())return;
            const double cap=mesh.bounding_box().max.z()-bed;
            if(!std::isfinite(cap)||cap>1800.)throw SlicingError("Variable SLA height exceeds planning range.");
            sla::add_variable_sla_facets(facets,mesh.its,bed,cap,top,true,cancel);
        };
        add(shell);
        if(!object.interior.indices.empty())sla::add_variable_sla_facets(facets,object.interior,bed,shell_top,top,false,cancel);
        add(object.support);add(object.pad);
        if(!object.pad.empty())boundaries.push_back(object.pad.bounding_box().max.z()-bed);
        const double local_top=std::max({shell_top,object.support.empty()?0.:object.support.bounding_box().max.z()-bed,
            object.pad.empty()?0.:object.pad.bounding_box().max.z()-bed});
        for(const auto& hole:object.holes)sla::add_variable_sla_facets(facets,hole.its,bed,local_top,top,false,cancel);
        progress(++done,total);
    }
    for(const auto& mesh:snapshot.cross_supports) {
        cancel();const double cap=mesh.bounding_box().max.z();
        if(!std::isfinite(cap)||cap>1800.)throw SlicingError("Variable SLA height exceeds planning range.");
        sla::add_variable_sla_facets(facets,mesh.its,0.,cap,top,true,cancel);progress(++done,total);
    }
    if(facets.empty())throw SlicingError("No actual SLA geometry for variable layer planning.");
    auto result=sla::plan_variable_sla(top,facets,options,boundaries,cancel);
    progress(total,total);return result;
}

sla::VariableSLAPlan SLAPrint::variable_sla_plan(const sla::VariableSLAOptions& options) const
{
    const auto geometry=capture_variable_sla_geometry();
    return sla::variable_sla_plan_from_snapshot(geometry,options,{[this]{throw_if_canceled();},{}});
}

sla::VariableSLAStack SLAPrint::variable_sla_sections(const sla::VariableSLAOptions& options) const
{
    const auto geometry=capture_variable_sla_geometry();
    return sla::variable_sla_sections_from_snapshot(geometry,options,{[this]{throw_if_canceled();},{}});
}

static sla::VariableSLAStack sla_sections_with_physical_plan(const sla::VariableSLAGeometrySnapshot& snapshot,
    sla::VariableSLAPlan plan,const sla::VariableSLAAnalysisControl& control)
{
    // This is geometry-only laser SLA analysis. It never changes the fixed
    // exposure stack, printer corrections, material profile or device job.
    sla::VariableSLAStack out;
    out.schedule=std::move(plan);
    const size_t count=out.schedule.layers.size();
    if(count==0||count>12000)throw SlicingError("Variable SLA geometry exceeds the layer budget.");
    out.sections.resize(count);
    size_t face_layers=0,vertices=0,output_vertices=0;
    std::vector<size_t> row_vertices(count,0);
    constexpr size_t max_face_layers=120000000,max_vertices=12000000,max_row_vertices=250000;
    auto cancel=[&]{if(control.cancel)control.cancel();};
    auto progress=[&](sla::VariableSLAProgressPhase phase,size_t done,size_t total){if(control.progress)control.progress(phase,done,total);};
    auto grid=[&](double bed) {
        std::vector<float> z;z.reserve(count);
        for(const auto& layer:out.schedule.layers) {
            const float sample=float(bed+layer.sample_mm);
            if(!std::isfinite(sample)||(!z.empty()&&sample<=z.back()))
                throw SlicingError("Variable SLA physical sampling coordinates are not representable.");
            z.push_back(sample);
        }
        return z;
    };
    using Sections=std::vector<ExPolygons>;
    auto slice=[&](const indexed_triangle_set& mesh,const std::vector<float>& z,const MeshSlicingParamsEx& params)->Sections {
        if(mesh.indices.empty())return Sections(count);
        if(mesh.indices.size()>(max_face_layers-face_layers)/count)
            throw SlicingError("Variable SLA mesh-layer work budget exceeded.");
        face_layers+=mesh.indices.size()*count;
        cancel();
        auto geometry=slice_mesh_ex(mesh,z,params,cancel);
        if(geometry.size()!=count)throw SlicingError("Variable SLA mesh slice count mismatch.");
        return geometry;
    };
    auto append=[&](size_t row_index,ExPolygons& destination,const ExPolygons& input,const sla::VariableSLAObjectSnapshot* object) {
        for(const auto& p:input) {
            if(p.contour.points.empty())continue;
            size_t work=p.contour.points.size();
            if(work>max_row_vertices)throw SlicingError("Variable SLA single layer contour budget exceeded.");
            for(const auto& hole:p.holes) {
                if(hole.points.size()>max_vertices-work)throw SlicingError("Variable SLA contour budget exceeded.");
                work+=hole.points.size();
            }
            const size_t copies=object?object->instances.size():1;
            if(work>max_row_vertices||copies==0||work>(max_vertices-vertices)/copies||
               work>(max_row_vertices-row_vertices[row_index])/copies)
                throw SlicingError("Variable SLA contour budget exceeded.");
            vertices+=work*copies;row_vertices[row_index]+=work*copies;
            if(!object){destination.push_back(p);continue;}
            for(const auto& instance:object->instances) {
                ExPolygon poly=p;
                // Same physical transform and winding correction as native
                // fixed exposure get_all_polygons(), not raster orientation.
                if(object->left_handed) {
                    auto mirror=[](Polygon& loop) {
                        std::reverse(loop.points.begin(),loop.points.end());
                        for(auto& v:loop.points)v.x()=-v.x();
                    };
                    mirror(poly.contour);for(auto& hole:poly.holes)mirror(hole);
                }
                poly.rotate(double(instance.rotation));
                poly.translate(Point{instance.shift.x(),instance.shift.y()});
                destination.emplace_back(std::move(poly));
            }
        }
    };
    size_t object_done=0;progress(sla::VariableSLAProgressPhase::Objects,0,snapshot.objects.size());
    for(const auto& object:snapshot.objects) {
        cancel();
        const auto& mesh=object.shell;
        const auto samples=grid(object.bed);
        const auto& model_params=object.model_params;
        auto model=slice(mesh.its,samples,model_params);
        MeshSlicingParamsEx regular_params=model_params;regular_params.mode=MeshSlicingParams::SlicingMode::Regular;
        const auto& cavity=object.interior;
        if(!cavity.indices.empty()) {
            indexed_triangle_set interior=cavity;sla::swap_normals(interior);
            const auto inside=slice(interior,samples,regular_params);
            for(size_t i=0;i<count;++i){cancel();model[i]=diff_ex(model[i],inside[i]);}
        }
        auto support=slice(object.support.its,samples,regular_params);
        auto pad=slice(object.pad.its,samples,regular_params);
        TriangleMesh hole_mesh;
        for(const auto& hole:object.holes){cancel();hole_mesh.merge(hole);}
        if(!hole_mesh.empty()) {
            // Same actual cutter mesh section/difference as cut_drainholes,
            // with strict complete layer count and reuse on all components.
            const auto holes=slice(hole_mesh.its,samples,MeshSlicingParamsEx{});
            for(size_t i=0;i<count;++i) {
                cancel();model[i]=diff_ex(model[i],holes[i]);
                support[i]=diff_ex(support[i],holes[i]);
                pad[i]=diff_ex(pad[i],holes[i]);
            }
        }
        for(size_t i=0;i<count;++i) {
            cancel();auto& row=out.sections[i];
            append(i,row.model,model[i],&object);append(i,row.support,support[i],&object);append(i,row.pad,pad[i],&object);
        }
        progress(sla::VariableSLAProgressPhase::Objects,++object_done,snapshot.objects.size());
    }
    const auto bed_grid=grid(0.);
    size_t cross_done=0;progress(sla::VariableSLAProgressPhase::CrossSupports,0,snapshot.cross_supports.size());
    for(const auto& solid:snapshot.cross_supports) {
        const auto cross=slice(solid.its,bed_grid,MeshSlicingParamsEx{});
        for(size_t i=0;i<count;++i){cancel();append(i,out.sections[i].support,cross[i],nullptr);}
        progress(sla::VariableSLAProgressPhase::CrossSupports,++cross_done,snapshot.cross_supports.size());
    }
    auto area=[](const ExPolygons& p){
        double total=0.;for(const auto& poly:p)total+=poly.area()*SCALING_FACTOR*SCALING_FACTOR;
        if(!std::isfinite(total)||total<0.)throw SlicingError("Invalid variable SLA section area.");
        return total;
    };
    progress(sla::VariableSLAProgressPhase::Merge,0,count);
    for(size_t i=0;i<count;++i) {
        cancel();auto& row=out.sections[i];
        row.model=union_ex(row.model);row.support=union_ex(row.support);row.pad=union_ex(row.pad);
        ExPolygons all=row.model;
        all.insert(all.end(),row.support.begin(),row.support.end());all.insert(all.end(),row.pad.begin(),row.pad.end());
        row.merged=union_ex(all);
        for(const auto* group:{&row.model,&row.support,&row.pad,&row.merged})for(const auto& p:*group) {
            if(p.contour.points.size()>max_vertices-output_vertices)throw SlicingError("Variable SLA merged output contour budget exceeded.");
            output_vertices+=p.contour.points.size();
            for(const auto& hole:p.holes) {
                if(hole.points.size()>max_vertices-output_vertices)throw SlicingError("Variable SLA merged output contour budget exceeded.");
                output_vertices+=hole.points.size();
            }
        }
        row.model_area_mm2=area(row.model);row.support_area_mm2=area(row.support);
        row.pad_area_mm2=area(row.pad);row.merged_area_mm2=area(row.merged);
        const auto height=out.schedule.layers[i].height_mm;
        out.model_volume_mm3+=row.model_area_mm2*height;out.support_volume_mm3+=row.support_area_mm2*height;
        out.pad_volume_mm3+=row.pad_area_mm2*height;out.merged_volume_mm3+=row.merged_area_mm2*height;
        out.peak_area_mm2=std::max(out.peak_area_mm2,row.merged_area_mm2);
        progress(sla::VariableSLAProgressPhase::Merge,i+1,count);
    }
    if(!(out.merged_volume_mm3>0.))throw SlicingError("Variable SLA merged geometry is empty.");
    cancel();progress(sla::VariableSLAProgressPhase::Finished,count,count);return out;
}

sla::VariableSLAStack sla::variable_sla_sections_from_snapshot(const sla::VariableSLAGeometrySnapshot& snapshot,
    const sla::VariableSLAOptions& options,const sla::VariableSLAAnalysisControl& control)
{
    return sla_sections_with_physical_plan(snapshot,sla::variable_sla_plan_from_snapshot(snapshot,options,control),control);
}
sla::VariableSLAStack sla::arc_reference_sections_from_snapshot(const sla::VariableSLAGeometrySnapshot& snapshot,
    double regular_mm,double& actual_height_mm,const sla::VariableSLAAnalysisControl& control)
{
    // Obtain the measured geometry extent using the existing bounded native
    // snapshot review, then use an independent explicit nominal grid.
    actual_height_mm=sla::variable_sla_plan_from_snapshot(snapshot,sla::VariableSLAOptions{},control).total_height_mm;
    return sla_sections_with_physical_plan(snapshot,sla::plan_arc_reference_grid(actual_height_mm,regular_mm),control);
}

SLAPlateCollisionReport review_sla_component_collisions(const std::vector<SLAGeometryComponents>& instances,
    size_t triangle_budget,size_t containment_budget)
{
    SLAPlateCollisionReport report;report.instances=instances.size();
    if(instances.size()>64){report.limited=true;return report;}
    struct Part {
        size_t instance;int kind;const TriangleMesh* mesh;BoundingBoxf3 bounds;
        std::unique_ptr<sla::IndexedMesh> index;
    };
    std::vector<Part> parts;
    size_t faces=0,vertices=0;
    for(size_t i=0;i<instances.size();++i) {
        const auto& instance=instances[i];
        const std::array<const TriangleMesh*,3> components={&instance.model,&instance.supports,&instance.pad};
        for(int kind=0;kind<3;++kind) {
            const auto* mesh=components[size_t(kind)];
            if(mesh->empty())continue;
            ++report.components;
            if(kind==0)++report.model_components;else if(kind==1)++report.support_components;else ++report.pad_components;
            if(mesh->its.indices.size()>1000000-faces||mesh->its.vertices.size()>1000000-vertices) {
                report.limited=true;return report;
            }
            faces+=mesh->its.indices.size();vertices+=mesh->its.vertices.size();
            if(std::any_of(mesh->its.vertices.begin(),mesh->its.vertices.end(),[](const Vec3f& v){
                return !v.allFinite()||v.cwiseAbs().maxCoeff()>1e7f;})||
               std::any_of(mesh->its.indices.begin(),mesh->its.indices.end(),[&](const Vec3i32& f){
                return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh->its.vertices.size();})) {
                ++report.invalid_components;continue;
            }
            parts.push_back({i,kind,mesh,mesh->bounding_box(),{}});
        }
    }
    constexpr size_t review_cap=2000000,component_cap=4096;
    for(size_t i=0;i<parts.size();++i)for(size_t j=i+1;j<parts.size();++j) {
        auto& a=parts[i];auto& b=parts[j];
        if(a.instance==b.instance)continue; // expected own tip/pad connections
        if(report.component_pairs>=component_cap){report.limited=true;return report;}
        ++report.component_pairs;
        if((a.bounds.max.array()+1e-4 < b.bounds.min.array()).any()||
           (b.bounds.max.array()+1e-4 < a.bounds.min.array()).any()) {
            ++report.broadphase_rejected;continue;
        }
        const size_t work=a.mesh->its.vertices.size()+b.mesh->its.vertices.size();
        if(report.triangle_candidates>=triangle_budget||report.containment_queries>=containment_budget||
           work>review_cap-report.reviewed_vertices){report.limited=true;return report;}
        if(!a.index)a.index=std::make_unique<sla::IndexedMesh>(a.mesh->its);
        // No exemption for contacts between separate printable instances.
        const auto surfaces=sla::assess_support_mesh_intersections(*a.index,{},b.mesh->its,0.,
            triangle_budget-report.triangle_candidates);
        const auto containment=sla::assess_support_containment(*a.index,{},b.mesh->its,0.,
            (containment_budget-report.containment_queries)/2);
        ++report.checked_pairs;
        report.triangle_candidates+=surfaces.candidate_pairs;
        const auto& f=containment.support_in_model;const auto& r=containment.model_in_support;
        report.containment_queries+=f.geometric_queries+r.geometric_queries;
        report.reviewed_vertices+=f.reviewed+r.reviewed;
        const size_t inside=f.outside_tip+r.outside_tip,ambiguous=f.ambiguous+r.ambiguous;
        report.surface_pairs+=surfaces.intersection_pairs;report.inside_vertices+=inside;report.ambiguous_vertices+=ambiguous;
        if(surfaces.invalid_faces||f.invalid||r.invalid)++report.invalid_components;
        if(surfaces.intersection_pairs||inside||ambiguous) {
            ++report.suspect_component_pairs;
            if(report.findings.size()<500)report.findings.push_back({a.instance,b.instance,a.kind,b.kind,surfaces.intersection_pairs,inside,ambiguous});
            else report.limited=true;
        }
        if(surfaces.limited||f.limited||r.limited||containment.reverse_unavailable||
           !surfaces.evaluated||!f.evaluated||!r.evaluated){report.limited=true;return report;}
    }
    return report;
}

namespace {
struct ExactNativeComponentRef {
    const SLAPrintObject* object;
    const SLAPrintObject::Instance* instance;
    const TriangleMesh* mesh;
    int kind;
};
std::vector<ExactNativeComponentRef> exact_native_component_refs(const PrintObjects& objects)
{
    std::vector<ExactNativeComponentRef> result;size_t instances=0;
    for(const auto* object:objects){
        if(!object||!object->model_object()||object->get_mesh_to_print().empty()||
           (object->config().hollowing_enable.value&&(&object->get_mesh_to_print()==&object->transformed_mesh())))continue;
        const std::array<const TriangleMesh*,3> mesh={&object->get_mesh_to_print(),&object->support_mesh(),&object->pad_mesh()};
        for(const auto& inst:object->instances()){
            if(++instances>64)throw SlicingError(L("Exact solid overlap exceeds the printable instance limit."));
            for(int kind=0;kind<3;++kind)if(!mesh[size_t(kind)]->empty())result.push_back({object,&inst,mesh[size_t(kind)],kind});
        }
    }
    return result;
}
TriangleMesh exact_native_component_mesh(const ExactNativeComponentRef& ref)
{
    const auto& obj=*ref.object;const auto& instance=*ref.instance;
    const auto transform=Geometry::assemble_transform(
        Vec3d(unscaled<double>(instance.shift.x()),unscaled<double>(instance.shift.y()),0.),
        double(instance.rotation)*Vec3d::UnitZ(),Vec3d::Ones(),
        obj.is_left_handed()?Vec3d(-1.,1.,1.):Vec3d::Ones());
    double zmin=obj.get_mesh_to_print().bounding_box().min.z();
    for(const auto* m:{&obj.support_mesh(),&obj.pad_mesh()})if(!m->empty())zmin=std::min(zmin,double(m->bounding_box().min.z()));
    TriangleMesh mesh=*ref.mesh;
    mesh.transform(transform,obj.is_left_handed());
    mesh.translate(0.f,0.f,float(-zmin)); // shared Z frame, never individually lower components
    return mesh;
}
}
std::vector<SLAExactComponentChoice> SLAPrint::plate_exact_components() const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    std::vector<SLAExactComponentChoice> result;
    for(const auto& ref:exact_native_component_refs(m_objects))
        result.push_back({ref.object->model_object()->name,ref.instance->instance_id.id,ref.mesh->its.indices.size(),ref.kind});
    return result;
}
SLAExactOverlapResult SLAPrint::plate_exact_overlap(size_t first,size_t second,bool try_shell_union) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    const auto refs=exact_native_component_refs(m_objects);SLAExactOverlapResult report;
    if(first==second||first>=refs.size()||second>=refs.size())return report;
    const auto& a=refs[first];const auto& b=refs[second];
    // Bound the actual selected mesh before copying; never treat an oversized
    // or unverified solid as a zero-volume overlap.
    if(a.mesh->its.indices.size()>250000||b.mesh->its.indices.size()>250000-a.mesh->its.indices.size()||
       a.mesh->its.vertices.size()>500000||b.mesh->its.vertices.size()>500000){report.limited=true;return report;}
    const TriangleMesh first_mesh=exact_native_component_mesh(a),second_mesh=exact_native_component_mesh(b);
    auto result=MeshBoolean::sla_validated_boolean(first_mesh,second_mesh,MeshBoolean::SLABooleanOperation::Intersection);
    if(!result.valid&&try_shell_union){
        report.shell_union_attempted=true;
        auto first_normal=MeshBoolean::sla_union_closed_shells_for_analysis(first_mesh);
        auto second_normal=MeshBoolean::sla_union_closed_shells_for_analysis(second_mesh);
        report.first_shells=first_normal.shells;report.second_shells=second_normal.shells;
        report.limited=first_normal.limited||second_normal.limited;
        if(first_normal.valid&&second_normal.valid&&(first_normal.changed||second_normal.changed)){
            result=MeshBoolean::sla_validated_boolean(TriangleMesh(std::move(first_normal.mesh)),TriangleMesh(std::move(second_normal.mesh)),MeshBoolean::SLABooleanOperation::Intersection);
            report.shell_union_applied=result.valid;
        }
    }
    report.valid=result.valid;report.empty=result.empty;
    report.first_volume_mm3=result.first_volume;report.second_volume_mm3=result.second_volume;report.overlap_volume_mm3=result.result_volume;
    return report;
}

SLAExactPlateReport SLAPrint::plate_exact_collision_report(bool try_shell_union,size_t pair_budget,size_t face_budget) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    SLAExactPlateReport report;
    for(const auto* object:m_objects)if(object&&(!object->model_object()||object->get_mesh_to_print().empty()||
        (object->config().hollowing_enable.value&&(&object->get_mesh_to_print()==&object->transformed_mesh()))))
        report.unavailable_instances+=object->instances().size();
    const auto refs=exact_native_component_refs(m_objects);
    report.components=refs.size();
    for(const auto& r:refs)report.choices.push_back({r.object->model_object()->name,r.instance->instance_id.id,r.mesh->its.indices.size(),r.kind});
    auto different=[&](size_t i,size_t j){return refs[i].instance->instance_id.id!=refs[j].instance->instance_id.id;};
    for(size_t i=0;i<refs.size();++i)for(size_t j=i+1;j<refs.size();++j)if(different(i,j))++report.cross_instance_pairs;
    if(!report.cross_instance_pairs)return report;
    // Fixed caps even for programmatic callers. The bounding boxes are
    // derived from the same physical transformed float meshes as the Boolean.
    pair_budget=std::min(pair_budget,size_t(32));face_budget=std::min(face_budget,size_t(1000000));
    size_t source_faces=0,source_vertices=0;
    for(const auto& r:refs){
        if(r.mesh->its.indices.size()>1000000-source_faces||r.mesh->its.vertices.size()>1000000-source_vertices){
            report.limited=true;report.unchecked_pairs=report.cross_instance_pairs;return report;
        }
        source_faces+=r.mesh->its.indices.size();source_vertices+=r.mesh->its.vertices.size();
    }
    struct Bounds{BoundingBoxf3 box;bool valid=false;};
    std::vector<Bounds> bounds(refs.size());
    auto finite_mesh=[](const TriangleMesh& mesh){
        return !mesh.empty()&&!mesh.its.vertices.empty()&&
            std::none_of(mesh.its.vertices.begin(),mesh.its.vertices.end(),[](const Vec3f& v){return !v.allFinite()||v.cwiseAbs().maxCoeff()>1e7f;})&&
            std::none_of(mesh.its.indices.begin(),mesh.its.indices.end(),[&](const Vec3i32& f){return f.minCoeff()<0||size_t(f.maxCoeff())>=mesh.its.vertices.size();});
    };
    for(size_t i=0;i<refs.size();++i){
        if(!finite_mesh(*refs[i].mesh)){++report.invalid_components;continue;}
        const auto mesh=exact_native_component_mesh(refs[i]);
        if(!finite_mesh(mesh)){++report.invalid_components;continue;}
        bounds[i]={mesh.bounding_box(),true};
    }
    size_t spent=0;
    for(size_t i=0;i<refs.size();++i)for(size_t j=i+1;j<refs.size();++j){
        if(!different(i,j))continue;
        if(!bounds[i].valid||!bounds[j].valid){++report.unverified_pairs;continue;}
        const auto& a=bounds[i].box;const auto& b=bounds[j].box;
        if((a.max.array()+1e-4<b.min.array()).any()||(b.max.array()+1e-4<a.min.array()).any()){
            ++report.separated_pairs;continue; // conservative spatial separation, not closed-solid certification
        }
        const size_t faces=refs[i].mesh->its.indices.size()+refs[j].mesh->its.indices.size();
        if(report.exact_attempts>=pair_budget||faces>face_budget-spent){
            report.limited=true;++report.unchecked_pairs;continue;
        }
        spent+=faces;++report.exact_attempts;
        const auto exact=plate_exact_overlap(i,j,try_shell_union);
        if(exact.valid){
            if(exact.overlap_volume_mm3>0.)++report.positive_pairs;else ++report.zero_pairs;
        }else ++report.unverified_pairs;
        report.limited|=exact.limited;
        report.findings.push_back({i,j,exact.valid,exact.limited,exact.overlap_volume_mm3});
    }
    return report;
}

SLAPlateCollisionReport SLAPrint::plate_collision_report() const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    std::vector<SLAGeometryComponents> instances;
    std::vector<std::string> labels;
    size_t unavailable=0,faces=0,vertices=0;
    for(const auto* object:m_objects) {
        if(!object)continue;
        // The native preview may fall back to the unmodified solid if the
        // requested hollowed/drilled mesh is unavailable. Do not certify it.
        if(object->get_mesh_to_print().empty() ||
           (object->config().hollowing_enable.value&&(&object->get_mesh_to_print()==&object->transformed_mesh()))) {
            unavailable+=object->instances().size();continue;
        }
        for(const auto& instance:object->instances()) {
            if(instances.size()>=64) {
                SLAPlateCollisionReport report;report.limited=true;report.instances=instances.size();
                report.unavailable_geometry=unavailable;return report;
            }
            const auto& model=object->get_mesh_to_print();const auto& support=object->support_mesh();const auto& pad=object->pad_mesh();
            const auto f=model.its.indices.size()+support.its.indices.size()+pad.its.indices.size();
            const auto v=model.its.vertices.size()+support.its.vertices.size()+pad.its.vertices.size();
            if(f>1000000-faces||v>1000000-vertices) {
                SLAPlateCollisionReport report;report.limited=true;report.instances=instances.size();
                report.unavailable_geometry=unavailable;return report;
            }
            faces+=f;vertices+=v;
            labels.push_back(object->model_object()->name+" #"+std::to_string(instance.instance_id.id));
            instances.push_back(sla_instance_geometry(*object,instance));
        }
    }
    auto report=review_sla_component_collisions(instances);report.labels=std::move(labels);
    report.unavailable_geometry=unavailable;
    return report;
}

SLAPlateOverlapReport SLAPrint::plate_overlap_report(size_t vertex_budget,size_t pair_budget) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    SLAPlateOverlapReport report;report.total_layers=m_printer_input.size();
    if(report.total_layers>20000){report.limited=true;return report;}
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    size_t vertices=0;
    auto count_vertices=[](const ExPolygons& polygons) {
        size_t n=0;for(const auto& p:polygons){n+=p.contour.size();for(const auto& h:p.holes)n+=h.size();}return n;
    };
    auto spend=[&](size_t n) {
        if(n>vertex_budget-vertices)return false;vertices+=n;return true;
    };
    auto transform=[](ExPolygon& p,const SLAPrintObject::Instance& inst,bool mirror) {
        // Exact integer polygon transform as native merge_slices_and_eval_stats,
        // including winding reversal under reflection.
        if(mirror) {
            auto flip=[](Polygon& q){std::reverse(q.points.begin(),q.points.end());for(auto& pt:q)pt.x()=-pt.x();};
            flip(p.contour);for(auto& h:p.holes)flip(h);
        }
        p.rotate(double(inst.rotation));p.translate(inst.shift);
    };
    for(size_t li=0;li<m_printer_input.size();++li) {
        const auto& layer=m_printer_input[li];
        if(layer.slices().empty()){report.invalid=true;return report;}
        const double height=layer.slices().front().get().layer_height();
        const double z=unscaled<double>(layer.level())-.5*height;
        if(!(height>0.)||!std::isfinite(height)||!std::isfinite(z)){report.invalid=true;return report;}
        struct InstanceSection {size_t id;ExPolygons shape;BoundingBox bounds;};
        std::vector<InstanceSection> sections;
        for(const auto& wrapper:layer.slices()) {
            const auto& record=wrapper.get();const auto* object=record.print_obj();
            if(!object||std::abs(double(record.layer_height())-height)>1e-6){report.invalid=true;return report;}
            const auto& model=record.get_slice(soModel);const auto& supports=record.get_slice(soSupport);
            if(model.empty()&&supports.empty())continue;
            const size_t n=count_vertices(model)+count_vertices(supports);
            for(const auto& instance:object->instances()) {
                if(sections.size()>=64||!spend(n)){report.limited=true;return report;}
                ExPolygons shape=model;shape.insert(shape.end(),supports.begin(),supports.end());
                for(auto& poly:shape)transform(poly,instance,object->is_left_handed());
                shape=union_ex(shape);
                if(shape.empty())continue;
                if(!spend(count_vertices(shape))){report.limited=true;return report;}
                BoundingBox bounds;for(const auto& p:shape)bounds.merge(p.contour.bounding_box());
                sections.push_back({instance.instance_id.id,std::move(shape),bounds});
            }
        }
        ExPolygons overlaps;size_t layer_pairs=0;
        for(size_t a=0;a<sections.size();++a)for(size_t b=a+1;b<sections.size();++b) {
            if(sections[a].id==sections[b].id)continue;
            if(report.compared_pairs>=pair_budget){report.limited=true;return report;}
            ++report.compared_pairs;
            const auto& x=sections[a];const auto& y=sections[b];
            if(x.bounds.max.x()<=y.bounds.min.x()||y.bounds.max.x()<=x.bounds.min.x()||
               x.bounds.max.y()<=y.bounds.min.y()||y.bounds.max.y()<=x.bounds.min.y())continue;
            if(!spend(count_vertices(x.shape)+count_vertices(y.shape))){report.limited=true;return report;}
            auto intersection=intersection_ex(x.shape,y.shape);
            double pair_area=0.;for(const auto& p:intersection)pair_area+=p.area()*area_scale;
            if(!std::isfinite(pair_area)||pair_area<0.){report.invalid=true;return report;}
            if(pair_area<=1e-10)continue; // zero-measure touch is not area overlap
            if(!spend(count_vertices(intersection))){report.limited=true;return report;}
            ++layer_pairs;
            overlaps.insert(overlaps.end(),std::make_move_iterator(intersection.begin()),std::make_move_iterator(intersection.end()));
        }
        if(!overlaps.empty()) {
            const auto unique=union_ex(overlaps);
            if(!spend(count_vertices(unique))){report.limited=true;return report;}
            double area=0.;for(const auto& p:unique)area+=p.area()*area_scale;
            if(!std::isfinite(area)||area<0.){report.invalid=true;return report;}
            if(area>1e-10) {
                ++report.affected_layers;report.overlap_volume_mm3+=area*height;
                report.findings.push_back({li,layer_pairs,z,area});
                if(area>report.peak_area_mm2){report.peak_area_mm2=area;report.peak_layer=li+1;}
            }
        }
        ++report.checked_layers;
    }
    return report;
}

SLASupportChainStep sla_support_chain_step(const ExPolygons& section,const ExPolygons& previous_reachable,bool first_plate_layer,size_t& vertex_budget,size_t& pair_budget)
{
    SLASupportChainStep result;const double scale=SCALING_FACTOR*SCALING_FACTOR;
    auto vertices=[](const ExPolygon& p){size_t n=p.contour.size();for(const auto& h:p.holes)n+=h.size();return n;};
    for(const auto& region:section){const double area=region.area()*scale;
        if(!std::isfinite(area)||area<0.){SLASupportChainStep bad;bad.invalid=true;return bad;}if(area<=1.e-10)continue;
        const size_t n=vertices(region);if(n>vertex_budget){SLASupportChainStep bad;bad.limited=true;return bad;}vertex_budget-=n;
        ++result.regions;result.area_mm2+=area;bool reachable=first_plate_layer;
        if(!reachable)for(const auto& old:previous_reachable){const size_t m=vertices(old);
            if(!pair_budget||n>vertex_budget||m>vertex_budget-n){SLASupportChainStep bad;bad.limited=true;return bad;}--pair_budget;vertex_budget-=n+m;
            double shared=0.;for(const auto& overlap:intersection_ex(ExPolygons{region},ExPolygons{old}))shared+=overlap.area()*scale;
            if(!std::isfinite(shared)||shared<0.){SLASupportChainStep bad;bad.invalid=true;return bad;}
            if(shared>1.e-10){reachable=true;break;}}
        if(reachable)result.reachable.push_back(region);else{++result.unlinked_regions;result.unlinked_area_mm2+=area;}
    }
    return result;
}

SLASupportChainReport SLAPrint::support_chain_report(size_t vertex_budget,size_t pair_budget,size_t selected_layer) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    SLASupportChainReport result;
    auto denied=[](bool limited){SLASupportChainReport bad;bad.limited=limited;bad.invalid=!limited;return bad;};
    if(m_printer_input.size()>20000)return denied(true);
    struct State{size_t last=std::numeric_limits<size_t>::max();ExPolygons reachable;};
    std::map<const SLAPrintObject*,State> states;
    const ExPolygons empty;
    auto spend=[&](const ExPolygons& polygons){for(const auto& p:polygons){size_t n=p.contour.size();for(const auto& h:p.holes)n+=h.size();if(n>vertex_budget)return false;vertex_budget-=n;}return true;};
    size_t display_vertices=100000;
    auto transformed=[&](const ExPolygons& shape,const SLAPrintObject* object,ExPolygons& destination){
        for(const auto& instance:object->instances())for(auto polygon:shape){size_t n=polygon.contour.size();for(const auto& h:polygon.holes)n+=h.size();if(n>display_vertices||n>vertex_budget)return false;display_vertices-=n;vertex_budget-=n;
            if(object->is_left_handed()){auto flip=[](Polygon& q){std::reverse(q.points.begin(),q.points.end());for(auto& pt:q)pt.x()=-pt.x();};flip(polygon.contour);for(auto& h:polygon.holes)flip(h);}
            polygon.rotate(double(instance.rotation));polygon.translate(instance.shift);destination.push_back(std::move(polygon));}return true;};
    for(size_t li=0;li<m_printer_input.size();++li){const auto& layer=m_printer_input[li];if(layer.slices().empty())return denied(false);
        const double thickness=layer.slices().front().get().layer_height(),bottom=unscaled<double>(layer.level())-thickness;
        if(!(thickness>0.)||!std::isfinite(thickness)||!std::isfinite(bottom))return denied(false);
        const bool physical_adjacent=li>0&&std::abs(unscaled<double>(m_printer_input[li-1].level())-bottom)<=1.e-5;
        const bool plate_seed=li==0&&std::abs(bottom)<=1.e-5;
        double layer_unlinked=0.,layer_reachable=0.;size_t instances=0;
        for(const auto& wrapper:layer.slices()){const auto& record=wrapper.get();const auto* object=record.print_obj();
            if(!object||std::abs(double(record.layer_height())-thickness)>1.e-6)return denied(false);
            const size_t count=object->instances().size();if(!count)continue;if(count>64-instances)return denied(true);instances+=count;
            if(states.find(object)==states.end()&&states.size()>=64)return denied(true);
            auto& state=states[object];if(state.last==li)return denied(false);
            const auto& section=record.get_slice(soSupport);
            const bool adjacent=physical_adjacent&&state.last==li-1;
            if(!spend(section))return denied(true);const auto merged=union_ex(section);
            const auto step=sla_support_chain_step(merged,adjacent?state.reachable:empty,plate_seed,vertex_budget,pair_budget);
            if(step.limited||step.invalid)return denied(step.limited);
            state.last=li;state.reachable=step.reachable;
            if(!step.regions)continue;result.instance_layer_pairs+=count;result.regions+=step.regions*count;result.unlinked_regions+=step.unlinked_regions*count;
            result.volume_mm3+=step.area_mm2*count*thickness;layer_unlinked+=step.unlinked_area_mm2*count;layer_reachable+=std::max(0.,step.area_mm2-step.unlinked_area_mm2)*count;
            if(li==selected_layer){if(!spend(merged)||!spend(step.reachable))return denied(true);const auto unlinked=diff_ex(merged,step.reachable);
                if(!spend(unlinked)||!transformed(step.reachable,object,result.reachable_geometry)||!transformed(unlinked,object,result.unlinked_geometry))return denied(true);}
        }
        if(layer_reachable>1.e-10)result.reachable_layers.push_back(li);
        if(layer_unlinked>1.e-10){result.unlinked_layers.push_back(li);++result.affected_layers;result.unlinked_volume_mm3+=layer_unlinked*thickness;
            if(layer_unlinked>result.peak_area_mm2){result.peak_area_mm2=layer_unlinked;result.peak_layer=li+1;}}
        ++result.checked_layers;
    }
    return result;
}

ExPolygons SLAPrint::support_chain_layer_polygons(size_t layer,bool reachable) const
{
    if(!exposure_stack_ready()||layer>=m_printer_input.size())return {};
    auto result=support_chain_report(10000000,500000,layer);
    if(result.invalid||result.limited)throw SlicingError(L("Support-only connectivity incomplete; no partial classification."));
    return reachable?std::move(result.reachable_geometry):std::move(result.unlinked_geometry);
}

SLAMergedChainReport SLAPrint::merged_chain_report(size_t vertex_budget,size_t pair_budget,size_t selected_layer,bool trace_origins) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    SLAMergedChainReport report;
    auto denied=[](bool limited){SLAMergedChainReport bad;bad.limited=limited;bad.invalid=!limited;return bad;};
    if(m_printer_input.size()>20000)return denied(true);
    ExPolygons reachable;const ExPolygons empty;size_t display_budget=100000;
    struct OriginState{ExPolygon region;SLAMergedOriginTrace source;};std::vector<OriginState> previous_origins;
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    auto spend=[&](const ExPolygons& polygons,size_t& budget){for(const auto& p:polygons){size_t n=p.contour.size();for(const auto& h:p.holes)n+=h.size();if(n>budget)return false;budget-=n;}return true;};
    for(size_t i=0;i<m_printer_input.size();++i){
        const auto& layer=m_printer_input[i];if(layer.slices().empty())return denied(false);
        const double height=layer.slices().front().get().layer_height(),bottom=unscaled<double>(layer.level())-height;
        if(!(height>0.)||!std::isfinite(height)||!std::isfinite(bottom))return denied(false);
        const bool seed=i==0&&std::abs(bottom)<=1.e-5;
        const bool adjacent=i>0&&std::abs(unscaled<double>(m_printer_input[i-1].level())-bottom)<=1.e-5;
        // Native transformed_slices is the actual merged plate region, including model/support/pad.
        const auto& regions=layer.transformed_slices();const auto root=sla_support_chain_step(regions,adjacent?reachable:empty,seed,vertex_budget,pair_budget);
        const auto local=sla_support_chain_step(regions,adjacent?m_printer_input[i-1].transformed_slices():empty,seed,vertex_budget,pair_budget);
        if(root.limited||local.limited||root.invalid||local.invalid)return denied(root.limited||local.limited);
        if(root.regions!=local.regions||local.unlinked_regions>root.unlinked_regions)return denied(false);
        reachable=root.reachable;report.regions+=root.regions;report.unlinked_regions+=root.unlinked_regions;
        report.locally_isolated_regions+=local.unlinked_regions;report.inherited_unlinked_regions+=root.unlinked_regions-local.unlinked_regions;
        if(root.unlinked_regions>local.unlinked_regions)report.inherited_layer_indices.push_back(i);
        if(trace_origins&&i<=selected_layer){
            if(!spend(regions,vertex_budget)||!spend(root.reachable,vertex_budget))return denied(true);
            const auto current=diff_ex(regions,root.reachable);if(!spend(current,vertex_budget))return denied(true);
            std::vector<OriginState> next;size_t new_origins=0,positive_regions=0;
            for(const auto& region:current){const double area=region.area()*area_scale;if(!std::isfinite(area)||area<0.)return denied(false);if(area<=1.e-10)continue;
                ++positive_regions;SLAMergedOriginTrace chosen;bool inherited=false;
                if(adjacent)for(const auto& old:previous_origins){if(!pair_budget||!spend(ExPolygons{region},vertex_budget)||!spend(ExPolygons{old.region},vertex_budget))return denied(true);--pair_budget;
                    double overlap_area=0.;for(const auto& poly:intersection_ex(ExPolygons{region},ExPolygons{old.region}))overlap_area+=poly.area()*area_scale;
                    if(!std::isfinite(overlap_area)||overlap_area<0.)return denied(false);
                    if(overlap_area>1.e-10&&(!inherited||std::tie(old.source.source_layer,old.source.source_region)<std::tie(chosen.source_layer,chosen.source_region))){inherited=true;chosen=old.source;}}
                if(!inherited){++new_origins;chosen.source_layer=i+1;chosen.source_region=positive_regions;chosen.source_z_mm=bottom+.5*height;chosen.source_area_mm2=area;}
                chosen.current_area_mm2=area;next.push_back({region,chosen});if(i==selected_layer&&inherited)report.origins.push_back(chosen);
            }
            // Every inherited region must have a verified previous unlinked ancestor. Never guess from nearest geometry.
            if(positive_regions!=root.unlinked_regions||new_origins!=local.unlinked_regions)return denied(false);
            previous_origins=std::move(next);
        }
        if(i==selected_layer){
            if(!spend(regions,vertex_budget)||!spend(root.reachable,vertex_budget)||!spend(local.reachable,vertex_budget)||!spend(root.reachable,vertex_budget))return denied(true);
            // Region sets are actual merged integer contours on the physical plate. The local-reachable minus root-reachable class is inherited only.
            report.unlinked_geometry=diff_ex(regions,root.reachable);
            report.inherited_geometry=diff_ex(local.reachable,root.reachable);
            if(!spend(report.unlinked_geometry,vertex_budget)||!spend(report.inherited_geometry,vertex_budget)||!spend(report.unlinked_geometry,display_budget)||!spend(report.inherited_geometry,display_budget))return denied(true);
        }
        report.volume_mm3+=root.area_mm2*height;report.unlinked_volume_mm3+=root.unlinked_area_mm2*height;
        if(root.unlinked_regions){++report.affected_layers;report.affected_layer_indices.push_back(i);
            if(root.unlinked_area_mm2>report.peak_area_mm2){report.peak_area_mm2=root.unlinked_area_mm2;report.peak_layer=i+1;}}
        ++report.checked_layers;
    }
    return report;
}

ExPolygons SLAPrint::merged_chain_layer_polygons(size_t layer,bool inherited_only) const
{
    if(!exposure_stack_ready()||layer>=m_printer_input.size())return {};
    auto result=merged_chain_report(10000000,500000,layer);
    if(result.invalid||result.limited)throw SlicingError(L("Whole-print layer reachability incomplete; no partial classification."));
    return inherited_only?std::move(result.inherited_geometry):std::move(result.unlinked_geometry);
}

SLASupportOverlapReport SLAPrint::support_overlap_report(size_t vertex_budget,size_t pair_budget) const
{
    if(!exposure_stack_ready())throw SlicingError(L("Complete SLA slicing before checking plate geometry."));
    SLASupportOverlapReport report;report.total_layers=m_printer_input.size();
    if(report.total_layers>20000){report.limited=true;return report;}
    const double area_scale=SCALING_FACTOR*SCALING_FACTOR;
    size_t vertices=0;
    auto spend=[&](const ExPolygons& polygons){
        for(const auto& poly:polygons){
            if(poly.contour.size()>vertex_budget-vertices)return false;vertices+=poly.contour.size();
            for(const auto& hole:poly.holes){
                if(hole.size()>vertex_budget-vertices)return false;vertices+=hole.size();
            }
        }
        return true;
    };
    for(size_t li=0;li<m_printer_input.size();++li){
        const auto& layer=m_printer_input[li];
        if(layer.slices().empty()){report.invalid=true;return report;}
        const double thickness=layer.slices().front().get().layer_height(),z=unscaled<double>(layer.level())-.5*thickness;
        if(!(thickness>0.)||!std::isfinite(thickness)||!std::isfinite(z)){report.invalid=true;return report;}
        double layer_area=0.;size_t positive=0,instances=0;
        for(const auto& wrapper:layer.slices()){
            const auto& record=wrapper.get();const auto* object=record.print_obj();
            if(!object||std::abs(double(record.layer_height())-thickness)>1e-6){report.invalid=true;return report;}
            const auto& model=record.get_slice(soModel);const auto& supports=record.get_slice(soSupport);
            if(model.empty()||supports.empty())continue;
            const size_t count=object->instances().size();
            if(count>64-instances||count>pair_budget-report.instance_layer_pairs||!spend(model)||!spend(supports)){
                report.limited=true;return report;
            }
            instances+=count;report.instance_layer_pairs+=count;
            // Both sets share the same transformed object's local physical
            // coordinates. Subsequent instance XY rotation, translation and
            // reflection are area preserving. Measure each instance once.
            const auto model_union=union_ex(model),support_union=union_ex(supports);
            if(!spend(model_union)||!spend(support_union)){report.limited=true;return report;}
            const auto overlap=intersection_ex(model_union,support_union);
            if(!spend(overlap)){report.limited=true;return report;}
            double area=0.;for(const auto& p:overlap)area+=p.area()*area_scale;
            if(!std::isfinite(area)||area<0.){report.invalid=true;return report;}
            if(area<=1.e-10||!count)continue;
            positive+=count;layer_area+=area*double(count);
        }
        if(positive){
            report.positive_pairs+=positive;++report.affected_layers;
            report.overlap_volume_mm3+=layer_area*thickness;
            report.findings.push_back({li,positive,z,layer_area});
            if(layer_area>report.peak_area_mm2){report.peak_area_mm2=layer_area;report.peak_layer=li+1;}
        }
        ++report.checked_layers;
    }
    return report;
}

void SLAPrint::export_geometry_components(Zipper &zipper) const
{
    const auto components = geometry_components();
    const auto zip_path = boost::filesystem::path(zipper.get_filename());
    const auto directory = zip_path.parent_path();
    auto pack = [&](const char* name, const TriangleMesh &mesh) {
        if (mesh.empty()) return;
        const auto temp = directory / boost::filesystem::unique_path("sla-geometry-%%%%-%%%%-%%%%.stl");
        try {
            if (!mesh.write_binary(temp.string().c_str()))
                throw SlicingError(L("Failed to write SLA component STL."));
            const auto size = boost::filesystem::file_size(temp);
            if (size == 0 || size > size_t(-1) || size > static_cast<uintmax_t>(std::numeric_limits<std::streamsize>::max()))
                throw SlicingError(L("Invalid SLA component STL size."));
            std::vector<char> bytes(static_cast<size_t>(size));
            {
                boost::nowide::ifstream input(temp.string(), std::ios::binary);
                if (!input || !input.read(bytes.data(), static_cast<std::streamsize>(bytes.size())))
                    throw SlicingError(L("Failed to read SLA component STL."));
            }
            zipper.add_entry(name, bytes.data(), bytes.size());
            boost::filesystem::remove(temp);
        } catch (...) {
            boost::system::error_code ignored;
            boost::filesystem::remove(temp, ignored);
            throw;
        }
    };
    pack("model.stl", components.model);
    pack("supports.stl", components.supports);
    pack("pad.stl", components.pad);
    zipper.add_entry("README.txt");
    zipper << "Native SLA meshes in a shared millimeter frame, with original XY instance placement.\n"
              "Model, supports and pad share the same per-instance Z translation. Empty components are omitted.\n"
              "The meshes may intersect at intended joints; no boolean welding or layer-mask reconstruction is performed.\n"
              "Geometry export only, not a printer job.\n";
}

void SLAPrint::export_exposure_stack(Zipper &zipper) const
{
    const auto heights = exposure_layer_heights();
    if (heights.empty() || heights.size() != m_printer_input.size())
        throw Slic3r::SlicingError(L("SLA layer images are incomplete. Slice the entire plate before exporting."));
    for (size_t i=0; i<heights.size(); ++i) {
        const auto* image = m_printer->layer_view(i);
        if (!image || image->size() == 0 || std::string(image->extension()) != "png")
            throw Slic3r::SlicingError(L("The completed exposure stack is not PNG encoded."));
    }
    std::ostringstream csv;
    csv.imbue(std::locale::classic());
    csv << std::fixed << std::setprecision(6);
    csv << "layer,z_center_mm,thickness_mm,estimated_cycle_seconds,image\n";
    for (size_t i=0; i<heights.size(); ++i) {
        std::ostringstream name;
        name.imbue(std::locale::classic());
        name << "layers/" << std::setfill('0') << std::setw(6) << i+1 << ".png";
        const auto filename = name.str();
        const auto &raster = *m_printer->layer_view(i);
        zipper.add_entry(filename, raster.data(), raster.size());
        csv << i+1 << ',' << heights[i] << ',' << m_printer_input[i].slices().front().get().layer_height() << ',';
        if (i < m_print_statistics.layers_times.size())
            csv << m_print_statistics.layers_times[i];
        csv << ',' << filename << '\n';
    }
    zipper.add_entry("layers.csv");
    zipper << csv.str();
    zipper.add_entry("README.txt");
    zipper << "Exact native LCD exposure PNGs, oriented/mirrored per the selected printer profile.\n"
              "This ZIP is for inspection and processing; it is not a standalone printer job.\n"
              "Use Export SLA file for the SL1 machine archive.\n";
}

void SLAPrint::set_printer(SLAArchive *arch)
{
    invalidate_step(slapsRasterize);
    m_printer = arch;
    if (m_printer) m_printer->apply(m_printer_config);
}

bool SLAPrint::invalidate_step(SLAPrintStep step)
{
    bool invalidated = Inherited::invalidate_step(step);

    // propagate to dependent steps
    if (step == slapsMergeSlicesAndEval) {
        invalidated |= this->invalidate_all_steps();
    }

    return invalidated;
}

void SLAPrint::process(long long *time_cost_with_cache, bool use_cache)
{
    if (m_objects.empty())
        return;

    name_tbb_thread_pool_threads_set_locale();

    // Assumption: at this point the print objects should be populated only with
    // the model objects we have to process and the instances are also filtered

    Steps printsteps(this);

    // We want to first process all objects...
    std::vector<SLAPrintObjectStep> level1_obj_steps = {
        slaposHollowing, slaposDrillHoles, slaposObjectSlice, slaposSupportPoints, slaposSupportTree, slaposPad
    };

    // and then slice all supports to allow preview to be displayed ASAP
    std::vector<SLAPrintObjectStep> level2_obj_steps = {
        slaposSliceSupports
    };

    SLAPrintStep print_steps[] = { slapsMergeSlicesAndEval, slapsRasterize };

    double st = Steps::min_objstatus;

    BOOST_LOG_TRIVIAL(info) << "Start slicing process.";

#ifdef SLAPRINT_DO_BENCHMARK
    Benchmark bench;
#else
    struct {
        void start() {} void stop() {} double getElapsedSec() { return .0; }
    } bench;
#endif

    std::array<double, slaposCount + slapsCount> step_times {};

    auto apply_steps_on_objects =
        [this, &st, &printsteps, &step_times, &bench]
        (const std::vector<SLAPrintObjectStep> &steps)
    {
        double incr = 0;
        for (SLAPrintObject *po : m_objects) {
            for (SLAPrintObjectStep step : steps) {

                // Cancellation checking. Each step will check for
                // cancellation on its own and return earlier gracefully.
                // Just after it returns execution gets to this point and
                // throws the canceled signal.
                throw_if_canceled();

                st += incr;

                if (po->m_stepmask[step] && po->set_started(step)) {
                    m_report_status(*this, st, printsteps.label(step));
                    bench.start();
                    printsteps.execute(step, *po);
                    bench.stop();
                    step_times[step] += bench.getElapsedSec();
                    throw_if_canceled();
                    po->set_done(step);
                }

                incr = printsteps.progressrange(step);
            }
        }
    };

    apply_steps_on_objects(level1_obj_steps);
    apply_steps_on_objects(level2_obj_steps);

    // this would disable the rasterization step
    // std::fill(m_stepmask.begin(), m_stepmask.end(), false);

    st = Steps::max_objstatus;
    for(SLAPrintStep currentstep : print_steps) {
        throw_if_canceled();

        if (m_stepmask[currentstep] && set_started(currentstep)) {
            m_report_status(*this, st, printsteps.label(currentstep));
            bench.start();
            printsteps.execute(currentstep);
            bench.stop();
            step_times[slaposCount + currentstep] += bench.getElapsedSec();
            throw_if_canceled();
            set_done(currentstep);
        }

        st += printsteps.progressrange(currentstep);
    }

    // If everything vent well
    m_report_status(*this, 100, L("Slicing done"));

#ifdef SLAPRINT_DO_BENCHMARK
    std::string csvbenchstr;
    for (size_t i = 0; i < size_t(slaposCount); ++i)
        csvbenchstr += printsteps.label(SLAPrintObjectStep(i)) + ";";

    for (size_t i = 0; i < size_t(slapsCount); ++i)
        csvbenchstr += printsteps.label(SLAPrintStep(i)) + ";";

    csvbenchstr += "\n";
    for (double t : step_times) csvbenchstr += std::to_string(t) + ";";

    std::cout << "Performance stats: \n" << csvbenchstr << std::endl;
#endif

}

bool SLAPrint::invalidate_state_by_config_options(const std::vector<t_config_option_key> &opt_keys, bool &invalidate_all_model_objects)
{
    if (opt_keys.empty())
        return false;

    static std::unordered_set<std::string> steps_full = {
        "initial_layer_height",
        "material_correction",
        "material_correction_x",
        "material_correction_y",
        "material_correction_z",
        "zcorrection_layers",
        "relative_correction",
        "relative_correction_x",
        "relative_correction_y",
        "relative_correction_z",
        "absolute_correction",
        "elefant_foot_compensation",
        "elefant_foot_min_width",
        "gamma_correction"
    };

    // Cache the plenty of parameters, which influence the final rasterization only,
    // or they are only notes not influencing the rasterization step.
    static std::unordered_set<std::string> steps_rasterize = {
        "min_exposure_time",
        "max_exposure_time",
        "exposure_time",
        "min_initial_exposure_time",
        "max_initial_exposure_time",
        "initial_exposure_time",
        "display_width",
        "display_height",
        "display_pixels_x",
        "display_pixels_y",
        "display_mirror_x",
        "display_mirror_y",
        "display_orientation",
        "fast_tilt_time",
        "slow_tilt_time",
        "high_viscosity_tilt_time",
        "material_print_speed",
        "area_fill"
    };

    static std::unordered_set<std::string> steps_ignore = {
        "printable_area",
        "printable_height",
        "printer_technology",
        "sla_archive_format",
        "sla_output_precision",
        "filename_format",
        "bottle_cost",
        "bottle_volume",
        "bottle_weight",
        "material_density"
    };

    std::vector<SLAPrintStep> steps;
    std::vector<SLAPrintObjectStep> osteps;
    bool invalidated = false;

    for (const t_config_option_key &opt_key : opt_keys) {
        if (steps_rasterize.find(opt_key) != steps_rasterize.end()) {
            // Display and exposure/tilt changes invalidate merged statistics
            // and the final rasterization, without regenerating object supports.
            steps.emplace_back(slapsMergeSlicesAndEval);
            if(opt_key=="display_width"||opt_key=="display_height")for(SLAPrintObject* object:m_objects)
                if(sla_branching_tree_selected(object->config()))invalidated|=object->invalidate_step(slaposSupportTree);
        } else if (steps_ignore.find(opt_key) != steps_ignore.end()) {
            // These steps have no influence on the output. Just ignore them.
        } else if (steps_full.find(opt_key) != steps_full.end()) {
            steps.emplace_back(slapsMergeSlicesAndEval);
            osteps.emplace_back(slaposObjectSlice);
            invalidate_all_model_objects = true;
        } else {
            // All values should be covered.
            assert(false);
        }
    }

    sort_remove_duplicates(steps);
    for (SLAPrintStep step : steps)
        invalidated |= this->invalidate_step(step);
    sort_remove_duplicates(osteps);
    for (SLAPrintObjectStep ostep : osteps)
        for (SLAPrintObject *object : m_objects)
            invalidated |= object->invalidate_step(ostep);
    return invalidated;
}

// Returns true if an object step is done on all objects and there's at least one object.
bool SLAPrint::is_step_done(SLAPrintObjectStep step) const
{
    if (m_objects.empty())
        return false;
    std::scoped_lock<std::mutex> lock(this->state_mutex());
    for (const SLAPrintObject *object : m_objects)
        if (! object->is_step_done_unguarded(step))
            return false;
    return true;
}

SLAPrintObject::SLAPrintObject(SLAPrint *print, ModelObject *model_object)
    : Inherited(print, model_object)
    , m_stepmask(slaposCount, true)
    , m_transformed_rmesh([this](TriangleMesh &obj) {
        obj = m_model_object->raw_mesh();
        if (!obj.empty()) {
            obj.transform(m_trafo);
        }
    })
{}

SLAPrintObject::~SLAPrintObject() {}

// Called by SLAPrint::apply().
// This method only accepts SLAPrintObjectConfig option keys.
bool SLAPrintObject::invalidate_state_by_config_options(const std::vector<t_config_option_key> &opt_keys)
{
    if (opt_keys.empty())
        return false;

    std::vector<SLAPrintObjectStep> steps;
    bool invalidated = false;
    for (const t_config_option_key &opt_key : opt_keys) {
        if(opt_key=="support_cross_mini_identity"||opt_key=="support_cross_mini_links"){
            invalidated|=m_print->invalidate_step(slapsMergeSlicesAndEval);continue;
        }
        if (   opt_key == "hollowing_enable"
            || opt_key == "hollowing_keep_largest_cavity"
            || opt_key == "hollowing_lattice_enable"
            || opt_key == "hollowing_lattice_pitch"
            || opt_key == "hollowing_lattice_width"
            || opt_key == "hollowing_min_thickness"
            || opt_key == "hollowing_quality"
            || opt_key == "hollowing_closing_distance"
            ) {
            steps.emplace_back(slaposHollowing);
        } else if (
               opt_key == "layer_height"
            || opt_key == "faded_layers"
            || opt_key == "pad_enable"
            || opt_key == "pad_wall_thickness"
            || opt_key == "supports_enable"
            || opt_key == "support_object_elevation"
            || opt_key == "support_tree_type"
            || opt_key == "branchingsupport_object_elevation"
            || opt_key == "pad_around_object"
            || opt_key == "pad_around_object_everywhere"
            || opt_key == "slice_closing_radius"
            || opt_key == "slicing_mode") {
            steps.emplace_back(slaposObjectSlice);
        } else if (
               opt_key == "support_points_density_relative"
            || opt_key == "support_enforcers_only"
            || opt_key == "support_points_minimal_distance"
            || opt_key == "support_head_front_diameter"
            || opt_key == "branchingsupport_head_front_diameter") {
            // Automatic point placement uses the head diameter, not just the tree.
            steps.emplace_back(slaposSupportPoints);
        } else if (
               opt_key == "support_head_penetration"
            || opt_key == "support_head_width"
            || opt_key == "support_pillar_diameter"
            || opt_key == "support_small_pillar_diameter_percent"
            || opt_key == "support_max_bridges_on_pillar"
            || opt_key == "support_pillar_connection_mode"
            || opt_key == "support_crossbrace_diameter_percent"
            || opt_key == "support_crossbrace_width_overrides"
            || opt_key == "support_native_pillar_style"
            || opt_key == "support_native_head_shape"
            || opt_key == "support_manual_crossbrace_links"
            || opt_key == "support_manual_mini_links"
            || opt_key == "support_manual_head_widths"
            || opt_key == "support_crossbrace_suppressions"
            || opt_key == "support_buildplate_only"
            || opt_key == "support_base_diameter"
            || opt_key == "support_base_height"
            || opt_key == "support_critical_angle"
            || opt_key == "support_max_bridge_length"
            || opt_key == "support_max_pillar_link_distance"
            || opt_key == "support_base_safety_distance"
            || opt_key == "support_pillar_widening_factor"
            || opt_key == "support_max_weight_on_model"
            || opt_key.rfind("branchingsupport_",0)==0
            ) {
            steps.emplace_back(slaposSupportTree);
        } else if (
               opt_key == "pad_wall_height"
            || opt_key == "pad_brim_size"
            || opt_key == "pad_max_merge_distance"
            || opt_key == "pad_wall_slope"
            || opt_key == "pad_edge_radius"
            || opt_key == "pad_object_gap"
            || opt_key == "pad_object_connector_stride"
            || opt_key == "pad_object_connector_width"
            || opt_key == "pad_object_connector_penetration"
            ) {
            steps.emplace_back(slaposPad);
        } else {
            // All keys should be covered.
            assert(false);
        }
    }

    sort_remove_duplicates(steps);
    for (SLAPrintObjectStep step : steps)
        invalidated |= this->invalidate_step(step);
    return invalidated;
}

bool SLAPrintObject::invalidate_step(SLAPrintObjectStep step)
{
    bool invalidated = Inherited::invalidate_step(step);
    // propagate to dependent steps
    if (step == slaposHollowing) {
        invalidated |= this->invalidate_all_steps();
    } else if (step == slaposDrillHoles) {
        invalidated |= this->invalidate_steps({ slaposObjectSlice, slaposSupportPoints, slaposSupportTree, slaposPad, slaposSliceSupports });
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    } else if (step == slaposObjectSlice) {
        invalidated |= this->invalidate_steps({ slaposSupportPoints, slaposSupportTree, slaposPad, slaposSliceSupports });
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    } else if (step == slaposSupportPoints) {
        invalidated |= this->invalidate_steps({ slaposSupportTree, slaposPad, slaposSliceSupports });
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    } else if (step == slaposSupportTree) {
        invalidated |= this->invalidate_steps({ slaposPad, slaposSliceSupports });
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    } else if (step == slaposPad) {
        invalidated |= this->invalidate_steps({slaposSliceSupports});
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    } else if (step == slaposSliceSupports) {
        invalidated |= m_print->invalidate_step(slapsMergeSlicesAndEval);
    }
    return invalidated;
}

bool SLAPrintObject::invalidate_all_steps()
{
    const bool inherited_invalidated = Inherited::invalidate_all_steps();
    const bool print_invalidated     = m_print->invalidate_all_steps();
    return inherited_invalidated || print_invalidated;
}

double SLAPrintObject::get_elevation() const {
    if (is_zero_elevation(m_config)) return 0.;

    bool en = m_config.supports_enable.getBool();

    double ret = en ? sla_support_object_elevation(m_config) : 0.;

    if(m_config.pad_enable.getBool()) {
        // Normally the elevation for the pad itself would be the thickness of
        // its walls but currently it is half of its thickness. Whatever it
        // will be in the future, we provide the config to the get_pad_elevation
        // method and we will have the correct value
        sla::PadConfig pcfg = make_pad_cfg(m_config);
        if(!pcfg.embed_object) ret += pcfg.required_elevation();
    }

    return ret;
}

double SLAPrintObject::get_current_elevation() const
{
    if (is_zero_elevation(m_config)) return 0.;

    bool has_supports = is_step_done(slaposSupportTree);
    bool has_pad      = is_step_done(slaposPad);

    if(!has_supports && !has_pad)
        return 0;
    else if(has_supports && !has_pad) {
        return sla_support_object_elevation(m_config);
    }

    return get_elevation();
}

Vec3d SLAPrint::relative_correction() const
{
    Vec3d corr(1., 1., 1.);

    if(printer_config().relative_correction.values.size() >= 2) {
        corr.x() = printer_config().relative_correction_x.value;
        corr.y() = printer_config().relative_correction_y.value;
        corr.z() = printer_config().relative_correction_z.value;
    }

    if(material_config().material_correction.values.size() >= 2) {
        corr.x() *= material_config().material_correction_x.value;
        corr.y() *= material_config().material_correction_y.value;
        corr.z() *= material_config().material_correction_z.value;
    }

    return corr;
}

namespace { // dummy empty static containers for return values in some methods
const std::vector<ExPolygons> EMPTY_SLICES;
const TriangleMesh EMPTY_MESH;
const indexed_triangle_set EMPTY_TRIANGLE_SET;
const ExPolygons EMPTY_SLICE;
const std::vector<sla::SupportPoint> EMPTY_SUPPORT_POINTS;
}

const SliceRecord SliceRecord::EMPTY(0, std::nanf(""), 0.f);

const std::vector<sla::SupportPoint>& SLAPrintObject::get_support_points() const
{
    return m_supportdata? m_supportdata->pts : EMPTY_SUPPORT_POINTS;
}

SLADrainConnectivity analyze_sla_bore_connectivity(const std::vector<SLADrainOpenLayer>& layers,size_t& contour_budget,size_t& pair_budget)
{
    SLADrainConnectivity result;
    if(layers.size()<2||!layers.front().slice_record)return result;
    result.sampled_layers=layers.size();result.first_record=layers.front().slice_record;result.last_record=layers.back().slice_record;
    const double mm2_scale=SCALING_FACTOR*SCALING_FACTOR;
    auto vertices=[](const ExPolygon& poly){size_t n=poly.contour.points.size();for(const auto& hole:poly.holes)n+=hole.points.size();return n;};
    ExPolygons reachable;
    for(const auto& poly:layers.front().free_regions)if(poly.area()*mm2_scale>1.e-6)reachable.push_back(poly);
    if(reachable.empty())result.first_unreachable_record=layers.front().slice_record;
    double min_transition=std::numeric_limits<double>::infinity();
    for(size_t i=1;i<layers.size();++i){
        if(!layers[i].slice_record||layers[i].slice_record<=layers[i-1].slice_record)return {};
        if(layers[i].slice_record!=layers[i-1].slice_record+1){++result.gaps;reachable.clear();continue;}
        ExPolygons next;double transition=0.;
        for(const auto& target:layers[i].free_regions){
            if(target.area()*mm2_scale<=1.e-6)continue;
            double shared=0.;
            for(const auto& source:reachable){
                if(!pair_budget){SLADrainConnectivity denied;denied.limited=true;return denied;}--pair_budget;
                const size_t a=vertices(source),b=vertices(target);
                if(a>contour_budget||b>contour_budget-a){SLADrainConnectivity denied;denied.limited=true;return denied;}contour_budget-=a+b;
                for(const auto& overlap:intersection_ex(ExPolygons{source},ExPolygons{target}))shared+=overlap.area()*mm2_scale;
            }
            // Only a positive-area intersection from an already reachable component propagates.
            if(shared>1.e-6){next.push_back(target);transition+=shared;}
        }
        if(!std::isfinite(transition)||transition<0.)return {};
        min_transition=std::min(min_transition,transition);
        if(next.empty()&&!result.first_unreachable_record&&!result.gaps)result.first_unreachable_record=layers[i].slice_record;
        reachable=std::move(next);
    }
    result.evaluated=result.gaps==0;result.continuous=result.evaluated&&!reachable.empty()&&!result.first_unreachable_record;
    if(result.evaluated&&std::isfinite(min_transition))result.minimum_transition_mm2=min_transition;
    return result;
}

SLADrainCoreReport analyze_sla_drain_cores(const TriangleMesh& original,const sla::DrainHoles& holes,
    const std::vector<SLADrainCoreLayerView>& layers,size_t work_limit,size_t contour_limit,size_t selected_hole,size_t selected_record,bool check_connectivity)
{
    SLADrainCoreReport report;
    if(original.its.indices.empty()||original.its.vertices.empty()||layers.empty()){report.geometry_unavailable=true;return report;}
    if(holes.size()>64||layers.size()>20000||original.its.indices.size()>250000||original.its.vertices.size()>500000){report.limited=true;return report;}
    for(const auto& p:original.its.vertices)if(!p.allFinite()){report.geometry_unavailable=true;return report;}
    for(const auto& tri:original.its.indices)for(int k=0;k<3;++k)if(tri[k]<0||size_t(tri[k])>=original.its.vertices.size()){
        report.geometry_unavailable=true;return report;}
    if(its_num_open_edges(original.its)!=0){report.geometry_unavailable=true;return report;}
    for(size_t i=0;i<layers.size();++i)if(!std::isfinite(layers[i].z_mm)||!std::isfinite(layers[i].thickness_mm)||
        layers[i].thickness_mm<=0.||(i&&layers[i].z_mm<=layers[i-1].z_mm)){report.geometry_unavailable=true;return report;}
    size_t work=work_limit,contour=contour_limit,pairs=200000;std::vector<SLADrainCoreFinding> findings;SLADrainCoreSection selected_section;
    auto vertices=[](const ExPolygons& section){size_t total=0;for(const auto& poly:section){
        total+=poly.contour.points.size();for(const auto& hole:poly.holes)total+=hole.points.size();}return total;};
    const double mm2_scale=SCALING_FACTOR*SCALING_FACTOR;
    auto intersection_area=[&](const ExPolygons& core,const ExPolygons& other,double& area,ExPolygons* geometry=nullptr){
        const size_t n=vertices(core),o=vertices(other);
        if(n>contour||o>contour-n)return false;contour-=n+o;
        area=0.;if(!other.empty()){
            auto clipped=intersection_ex(core,other);for(const auto& poly:clipped)area+=poly.area()*mm2_scale;
            if(geometry){const size_t n_out=vertices(clipped);if(n_out>contour)return false;contour-=n_out;*geometry=std::move(clipped);}}
        return std::isfinite(area)&&area>=0.;
    };
    for(size_t index=0;index<holes.size();++index){
        auto bore=holes[index];
        if(!bore.pos.allFinite()||!bore.normal.allFinite()||!std::isfinite(bore.radius)||!std::isfinite(bore.height)||
           bore.radius<=0.f||bore.height<=0.f||!bore.valid_taper()||bore.normal.squaredNorm()<.99f||bore.normal.squaredNorm()>1.01f){
            report.geometry_unavailable=true;return report;}
        // An interior 60%-radius bore core avoids classifying boundary
        // discretization as a blocked passage. It is not the entire hole.
        auto core_mesh=bore.to_mesh();if(core_mesh.indices.empty()||core_mesh.vertices.empty()){report.geometry_unavailable=true;return report;}
        const Vec3f axis=bore.normal.normalized();
        for(auto& v:core_mesh.vertices){const Vec3f delta=v-bore.pos;const Vec3f axial=axis*delta.dot(axis);v=bore.pos+axial+.6f*(delta-axial);}
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;for(const auto& v:core_mesh.vertices){
            if(!v.allFinite()){report.geometry_unavailable=true;return report;}lo=std::min(lo,double(v.z()));hi=std::max(hi,double(v.z()));}
        std::vector<float> levels;std::vector<size_t> source_indices;
        for(size_t j=0;j<layers.size();++j)if(layers[j].z_mm>lo+1.e-6&&layers[j].z_mm<hi-1.e-6){
            levels.push_back(float(layers[j].z_mm));source_indices.push_back(j);}
        SLADrainCoreFinding finding;finding.hole_index=index+1;std::vector<SLADrainOpenLayer> open_layers;
        if(levels.empty()){findings.push_back(finding);continue;}
        if(std::adjacent_find(levels.begin(),levels.end(),std::greater_equal<float>())!=levels.end()){report.geometry_unavailable=true;return report;}
        const size_t faces=original.its.indices.size()+core_mesh.indices.size();
        if(levels.size()>work/faces){report.limited=true;return report;}work-=faces*levels.size();
        MeshSlicingParamsEx params;
        const auto cores=slice_mesh_ex(core_mesh,levels,params);
        const auto raw=slice_mesh_ex(original.its,levels,params);
        if(cores.size()!=levels.size()||raw.size()!=levels.size()){report.geometry_unavailable=true;return report;}
        for(size_t j=0;j<levels.size();++j){
            if(cores[j].empty())continue;
            ++finding.sampled_layers;const auto& layer=layers[source_indices[j]];
            const size_t record_id=layer.slice_record?layer.slice_record:source_indices[j]+1;
            const bool capture=selected_hole==index+1&&selected_record==record_id;
            double original_area=0.,model_area=0.,support_area=0.;ExPolygons model_clip,support_clip;
            if(!intersection_area(cores[j],raw[j],original_area,capture?&selected_section.original_overlap:nullptr)||
                (layer.model&&!intersection_area(cores[j],*layer.model,model_area,(capture||check_connectivity)?&model_clip:nullptr))||
                (layer.support&&!intersection_area(cores[j],*layer.support,support_area,(capture||check_connectivity)?&support_clip:nullptr))){report.limited=true;return report;}
            if(check_connectivity){
                auto subtract=[&](const ExPolygons& from,const ExPolygons& mask,ExPolygons& free){
                    const size_t a=vertices(from),b=vertices(mask);if(a>contour||b>contour-a)return false;contour-=a+b;
                    free=mask.empty()?from:diff_ex(from,mask);const size_t n=vertices(free);if(n>contour)return false;contour-=n;return true;};
                ExPolygons after_model,free;
                if(!subtract(cores[j],model_clip,after_model)||!subtract(after_model,support_clip,free)){report.limited=true;return report;}
                open_layers.push_back({record_id,std::move(free)});
            }
            if(capture){selected_section.model_overlap=std::move(model_clip);selected_section.support_overlap=std::move(support_clip);}
            if(original_area>1.e-6)++finding.original_shell_layers;
            if(model_area>1.e-6)++finding.model_residual_layers;
            if(support_area>1.e-6)++finding.support_residual_layers;
            const SLADrainCoreSample sample{record_id,layer.z_mm,original_area,model_area,support_area};
            if(capture){const size_t n=vertices(cores[j]);if(n>contour){report.limited=true;return report;}contour-=n;
                selected_section.hole_index=index+1;selected_section.sample=sample;selected_section.core=cores[j];}
            finding.samples.push_back(sample);
            // First physical layer wins equal maxima; absence remains record zero.
            if(model_area>1.e-6&&model_area>finding.model_peak.model_area_mm2)finding.model_peak=sample;
            if(support_area>1.e-6&&support_area>finding.support_peak.support_area_mm2)finding.support_peak=sample;
            finding.original_core_mm3+=original_area*layer.thickness_mm;
            finding.model_residual_mm3+=model_area*layer.thickness_mm;
            finding.support_residual_mm3+=support_area*layer.thickness_mm;
        }
        if(check_connectivity){finding.connectivity=analyze_sla_bore_connectivity(open_layers,contour,pairs);
            if(finding.connectivity.limited){report.limited=true;return report;}}
        findings.push_back(finding);
    }
    report.holes=std::move(findings);report.section=std::move(selected_section);report.evaluated=true;return report;
}

SLADrainCoreReport SLAPrintObject::drain_core_report(size_t selected_hole,size_t selected_record,bool check_connectivity) const
{
    if(!is_step_done(slaposObjectSlice)||!is_step_done(slaposSliceSupports)||!m_model_object){
        SLADrainCoreReport report;report.geometry_unavailable=true;return report;}
    const auto holes=transformed_drainhole_points();
    if(holes.size()!=m_model_object->sla_drain_holes.size()){SLADrainCoreReport report;report.geometry_unavailable=true;return report;}
    std::vector<SLADrainCoreLayerView> layers;layers.reserve(m_slice_index.size());
    size_t slice_record=0;
    for(const auto& record:m_slice_index){
        ++slice_record;
        const bool model=record.get_slice_idx(soModel)!=SliceRecord::NONE;
        const bool support=record.get_slice_idx(soSupport)!=SliceRecord::NONE;
        if(!model&&!support)continue;
        layers.push_back({model?&record.get_slice(soModel):nullptr,support?&record.get_slice(soSupport):nullptr,record.slice_level(),record.layer_height(),slice_record});
    }
    return analyze_sla_drain_cores(transformed_mesh(),holes,layers,12000000,2000000,selected_hole,selected_record,check_connectivity);
}

SLACavityReport SLAPrintObject::cavity_report(size_t pair_limit,bool include_volume,size_t pocket_layer,double vent_area_threshold_mm2,size_t cavity_component,size_t cavity_layer,double bore_diameter_mm) const
{
    // Use the native model sections after actual hollow/drain subtraction
    // and printer corrections, not the preview mesh or support/raft areas.
    if (!is_step_done(slaposObjectSlice)) { SLACavityReport report; report.invalid_layers=true; return report; }
    std::vector<SLACavityLayerView> layers;
    layers.reserve(m_model_slices.size());
    for (const auto& record:m_slice_index) {
        const size_t id=record.get_slice_idx(soModel);
        if (id==SliceRecord::NONE) continue;
        if (id>=m_model_slices.size() || id!=layers.size()) {
            SLACavityReport report; report.invalid_layers=true; return report;
        }
        layers.push_back({&m_model_slices[id],record.slice_level(),record.layer_height()});
    }
    if (layers.size()!=m_model_slices.size()) { SLACavityReport report; report.invalid_layers=true; return report; }
    auto report=analyze_sla_cavities(layers,pair_limit,include_volume,pocket_layer,vent_area_threshold_mm2,cavity_component,cavity_layer);
    if(report.evaluated&&report.selected_cavity_wall_path.valid){
        // Never validate against the solid fallback if the real hollowed or
        // drilled mesh was not available to the native pipeline.
        if(!is_step_done(slaposDrillHoles)||(m_hollowing_data&&m_hollowing_data->hollow_mesh_with_holes_trimmed.empty()))
            report.selected_cavity_wall_ray.geometry_unavailable=true;
        else report.selected_cavity_wall_ray=verify_sla_cavity_wall_ray(transformed_mesh(),get_mesh_to_print(),
            report.selected_cavity_wall_path,report.selected_cavity_z_mm);
    }
    if(bore_diameter_mm>0.&&report.selected_cavity_wall_ray.valid&&!report.selected_cavity_wall_ray.geometry_unavailable)
        report.selected_cavity_bore=verify_sla_cavity_bore_rays(transformed_mesh(),get_mesh_to_print(),report.selected_cavity_wall_ray,bore_diameter_mm);
    else report.selected_cavity_bore.diameter_mm=bore_diameter_mm;
    if(report.selected_cavity_bore.valid)
        report.selected_cavity_bore_solid=review_sla_bore_solid(get_mesh_to_print(),report.selected_cavity_wall_ray,report.selected_cavity_bore);
    if(report.selected_cavity_bore.valid)
        report.selected_cavity_bore_clearance=review_sla_bore_clearance(report.selected_cavity_wall_ray,report.selected_cavity_bore,
            m_config.supports_enable.getBool(),is_step_done(slaposSupportTree)?&support_mesh():nullptr,
            m_config.pad_enable.getBool(),is_step_done(slaposPad)?&pad_mesh():nullptr);
    return report;
}

sla::WallThicknessReport SLAPrintObject::wall_thickness_report(double threshold_mm, size_t sample_limit) const
{
    // Do not analyze a solid fallback when the drilled 3D preview failed.
    // Its actual sliced layers may still contain cavities/holes.
    if (!is_step_done(slaposDrillHoles) ||
        (m_hollowing_data && m_hollowing_data->hollow_mesh_with_holes_trimmed.empty())) {
        sla::WallThicknessReport out;
        out.threshold_mm=threshold_mm;
        out.geometry_unavailable=true;
        return out;
    }
    return sla::assess_wall_thickness(get_mesh_to_print().its,threshold_mm,sample_limit);
}

sla::SupportQualityReport SLAPrintObject::support_quality() const
{
    if (!m_supportdata || !is_step_done(slaposSupportPoints))
        return {};
    static const std::vector<Vec3f> empty;
    const auto& vertices = is_step_done(slaposSupportTree) ? support_mesh().its.vertices : empty;
    const double penetration = m_config.support_head_penetration.getFloat();
    auto report = sla::assess_support_quality(m_supportdata->emesh, m_supportdata->pts,
        vertices, penetration);
    if (is_step_done(slaposSupportTree) && !support_mesh().empty()) {
        report.mesh_intersections = sla::assess_support_mesh_intersections(
            m_supportdata->emesh, m_supportdata->pts, support_mesh().its, penetration);
        report.containment = sla::assess_support_containment(
            m_supportdata->emesh, m_supportdata->pts, support_mesh().its, penetration);
        if (m_supportdata->support_tree_ptr)
            report.member_clearance = m_supportdata->support_tree_ptr->member_clearance_report();
    }
    return report;
}

sla::SupportMemberExactOverlap SLAPrintObject::exact_support_component_overlap(size_t first,size_t second) const
{
    if(!m_supportdata||!is_step_done(slaposSupportTree)||!m_supportdata->support_tree_ptr)return {};
    return m_supportdata->support_tree_ptr->exact_component_overlap(first,second);
}

sla::HeadWidthReport SLAPrintObject::head_width_report() const
{
    if(!m_supportdata||!is_step_done(slaposSupportTree)||!m_supportdata->support_tree_ptr)return {};
    return m_supportdata->support_tree_ptr->head_width_report();
}

sla::PedestalSizeReport SLAPrintObject::pedestal_size_report() const
{
    if(!m_supportdata||!is_step_done(slaposSupportTree)||!m_supportdata->support_tree_ptr)return {};
    return m_supportdata->support_tree_ptr->pedestal_size_report();
}

const indexed_triangle_set* SLAPrintObject::miniature_base_support_mesh() const
{
    if(!m_supportdata||!is_step_done(slaposSupportTree)||!m_supportdata->support_tree_ptr)return nullptr;
    return m_supportdata->support_tree_ptr->miniature_base_mesh();
}

sla::SupportSolidDisplay SLAPrintObject::support_solid_display() const
{
    if(!m_supportdata||!is_step_done(slaposSupportTree)||!m_supportdata->support_tree_ptr)return {};
    return m_supportdata->support_tree_ptr->support_solid_display();
}

const std::vector<ExPolygons> &SLAPrintObject::get_support_slices() const
{
    // assert(is_step_done(slaposSliceSupports));
    if (!m_supportdata) return EMPTY_SLICES;
    return m_supportdata->support_slices;
}

const ExPolygons &SliceRecord::get_slice(SliceOrigin o) const
{
    size_t idx = o == soModel ? m_model_slices_idx : m_support_slices_idx;

    if(m_po == nullptr) return EMPTY_SLICE;

    const std::vector<ExPolygons>& v = o == soModel? m_po->get_model_slices() :
                                                     m_po->get_support_slices();

    return idx >= v.size() ? EMPTY_SLICE : v[idx];
}

bool SLAPrintObject::has_mesh(SLAPrintObjectStep step) const
{
    switch (step) {
    case slaposDrillHoles:
        return m_hollowing_data && !m_hollowing_data->hollow_mesh_with_holes.empty();
    case slaposSupportTree:
        return ! this->support_mesh().empty();
    case slaposPad:
        return ! this->pad_mesh().empty();
    default:
        return false;
    }
}

TriangleMesh SLAPrintObject::get_mesh(SLAPrintObjectStep step) const
{
    switch (step) {
    case slaposSupportTree:
        return this->support_mesh();
    case slaposPad:
        return this->pad_mesh();
    case slaposDrillHoles:
        if (m_hollowing_data)
            return get_mesh_to_print();
        [[fallthrough]];
    default:
        return TriangleMesh();
    }
}

const TriangleMesh& SLAPrintObject::support_mesh() const
{
    if(m_config.supports_enable.getBool() && m_supportdata)
        return m_supportdata->tree_mesh;

    return EMPTY_MESH;
}

const TriangleMesh& SLAPrintObject::pad_mesh() const
{
    if(m_config.pad_enable.getBool() && m_supportdata)
        return m_supportdata->pad_mesh;

    return EMPTY_MESH;
}

const indexed_triangle_set &SLAPrintObject::hollowed_interior_mesh() const
{
    if (m_hollowing_data && m_hollowing_data->interior &&
        m_config.hollowing_enable.getBool())
        return sla::get_mesh(*m_hollowing_data->interior);

    return EMPTY_TRIANGLE_SET;
}

const TriangleMesh &SLAPrintObject::transformed_mesh() const {
    // we need to transform the raw mesh...
    // currently all the instances share the same x and y rotation and scaling
    // so we have to extract those from e.g. the first instance and apply to the
    // raw mesh. This is also true for the support points.
    // BUT: when the support structure is spawned for each instance than it has
    // to omit the X, Y rotation and scaling as those have been already applied
    // or apply an inverse transformation on the support structure after it
    // has been created.

    return m_transformed_rmesh.get();
}

sla::SupportPoints SLAPrintObject::transformed_support_points() const
{
    assert(m_model_object != nullptr);
    auto spts = m_model_object->sla_support_points;
    auto tr = trafo().cast<float>();
    for (sla::SupportPoint& suppt : spts) {
        suppt.pos = tr * suppt.pos;
    }

    return spts;
}

sla::DrainHoles SLAPrintObject::transformed_drainhole_points() const
{
    assert(m_model_object != nullptr);
    auto pts = m_model_object->sla_drain_holes;
    const Transform3f tr = trafo().cast<float>();
    // Use the normal matrix of the complete transform, rather than
    // dividing world components by local scales after rotation.
    // This also keeps the cylinder axis unit length for ray intersections.
    if (!tr.matrix().allFinite() || std::abs(tr.linear().determinant()) < 1e-12f)
        return {};
    const auto normal_matrix = tr.linear().inverse().transpose().eval();
    pts.erase(std::remove_if(pts.begin(), pts.end(), [&](const sla::DrainHole &hl) {
        const Vec3f axis = normal_matrix * hl.normal;
        return !hl.pos.allFinite() || !axis.allFinite() || axis.squaredNorm() < 1e-12f ||
            !std::isfinite(hl.radius) || hl.radius <= 0.f || !std::isfinite(hl.height) || hl.height <= 0.f || !hl.valid_taper();
    }), pts.end());
    // The oblique cap must lie outside the local entry tangent plane.
    // Use the original transformed model, not the hole-subtracted preview.
    std::unique_ptr<sla::IndexedMesh> entry_surface;
    if (!pts.empty() && !transformed_mesh().empty())
        entry_surface=std::make_unique<sla::IndexedMesh>(transformed_mesh());
    for (sla::DrainHole &hl : pts) {
        const Vec3f physical_axis=(normal_matrix*hl.normal).normalized();
        if(hl.polygon_sides){
            const auto phase=sla::transformed_drain_polygon_phase(hl,tr.cast<double>(),physical_axis.cast<double>());
            if(!phase)throw Slic3r::SlicingError(L("A custom drain polygon's physical orientation cannot be verified."));
            hl.polygon_rotation_deg=float(*phase);
        }
        hl.pos = tr * hl.pos;
        hl.normal = physical_axis;

        // Now shift the hole a bit above the object and make it deeper to
        // compensate for it. This is to avoid problems when the hole is placed
        // on (nearly) flat surface.
        float extension=sla::HoleStickOutLength;
        if(hl.tapered()) {
            const auto checked=entry_surface?sla::verified_tapered_drain_entry_extension(*entry_surface,hl):std::optional<double>{};
            if(!checked)throw Slic3r::SlicingError(L("Tapered drain hole cannot clear the original surface. Reduce its tilt or taper and reslice."));
            extension=float(*checked);
        } else if(entry_surface)extension=float(sla::drain_hole_entry_extension(*entry_surface,hl));
        // Extrapolate the frustum only over the added outer cap. The
        // saved entry and inner end radii remain exact at their planes.
        if(hl.tapered()) hl.radius+=(hl.radius-hl.end_radius)*extension/hl.height;
        hl.pos -= hl.normal * extension;
        hl.height += extension;
    }

    return pts;
}

DynamicConfig SLAPrintStatistics::config() const
{
    DynamicConfig config;
    const std::string print_time = Slic3r::short_time(get_time_dhms(float(this->estimated_print_time)));
    config.set_key_value("print_time", new ConfigOptionString(print_time));
    config.set_key_value("objects_used_material", new ConfigOptionFloat(this->objects_used_material));
    config.set_key_value("support_used_material", new ConfigOptionFloat(this->support_used_material));
    config.set_key_value("total_cost", new ConfigOptionFloat(this->total_cost));
    config.set_key_value("total_weight", new ConfigOptionFloat(this->total_weight));
    return config;
}

DynamicConfig SLAPrintStatistics::placeholders()
{
    DynamicConfig config;
    for (const char *key : {
        "print_time", "total_cost", "total_weight",
        "objects_used_material", "support_used_material" })
        config.set_key_value(key, new ConfigOptionString(std::string("{") + key + "}"));

    return config;
}

std::string SLAPrintStatistics::finalize_output_path(const std::string &path_in) const
{
    std::string final_path;
    try {
        boost::filesystem::path path(path_in);
        DynamicConfig cfg = this->config();
        PlaceholderParser pp;
        std::string new_stem = pp.process(path.stem().string(), 0, &cfg);
        final_path = (path.parent_path() / (new_stem + path.extension().string())).string();
    }
    catch (const std::exception &ex) {
        BOOST_LOG_TRIVIAL(error) << "Failed to apply the print statistics to the export file name: " << ex.what();
        final_path = path_in;
    }
    return final_path;
}

void SLAPrint::StatusReporter::operator()(SLAPrint &         p,
                                          double             st,
                                          const std::string &msg,
                                          unsigned           flags,
                                          const std::string &logmsg)
{
    m_st = st;
    BOOST_LOG_TRIVIAL(info)
        << st << "% " << msg << (logmsg.empty() ? "" : ": ") << logmsg
        << log_memory_info();

    p.set_status(int(std::round(st)), msg, flags);
}

} // namespace Slic3r
