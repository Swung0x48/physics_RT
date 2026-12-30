#pragma once

// One accessor for the private IVP lists, timers and bitfields shared by
// capture and restore. No solver layout is part of the snapshot API.
#include "ivp_physics.hxx"
#include "ivp_core.hxx"
#include "ivp_real_object.hxx"
#include "ivp_mindist.hxx"
#include "ivp_friction.hxx"
#include "ivp_clustering_longrange.hxx"
#include "ivp_clustering_lrange_hash.hxx"
#include "ivp_hull_manager.hxx"
#include "ivp_cache_object.hxx"
#include "ivp_time.hxx"
#include "ivp_sim_unit.hxx"
#include "ivu_min_list.hxx"

class IVP_PhysicsRT_Snapshot {
public:
    // --- mindists ---
    static IVP_COLL_TYPE coll_type(const IVP_Mindist_Base& md) { return md.coll_type; }
    static void set_coll_type(IVP_Mindist_Base& md, IVP_COLL_TYPE t) { md.coll_type = t; }
    static unsigned sort_flag(const IVP_Mindist_Base& md) { return md.synapse_sort_flag; }
    static void set_sort_flag(IVP_Mindist_Base& md, unsigned f) { md.synapse_sort_flag = f & 3u; }
    static IVP_Time_CODE& recalc_time_stamp(IVP_Mindist& md) { return md.recalc_time_stamp; }
    // A synapse's own fields (status is protected; edge and l_obj are public).
    // Through the derived type: the friend is declared on IVP_Synapse_Real, and
    // a friend reaches a base's protected member only through the befriending
    // class's objects.
    static short synapse_status(const IVP_Synapse_Real& s) { return s.status; }
    static void set_synapse(IVP_Synapse_Real& s, IVP_Mindist* md, IVP_Real_Object* obj, const IVP_Compact_Edge* e,
                            IVP_SYNAPSE_POLYGON_STATUS st) {
        s.set_synapse_mindist(static_cast<IVP_Mindist_Base*>(md));
        s.l_obj = obj;
        s.edge = e;
        s.status = static_cast<short>(st);
    }
    static IVP_Synapse*& synapse_next(IVP_Synapse& s) { return s.next; }
    static IVP_Synapse*& synapse_prev(IVP_Synapse& s) { return s.prev; }

    // --- OO watchers ---
    static IVP_OO_Watcher* make_watcher(IVP_Collision_Delegator* owner, IVP_Real_Object* a, IVP_Real_Object* b) {
        return new IVP_OO_Watcher(owner, a, b, IVP_OO_Watcher::DeferredMindists{});
    }
    static IVP_Synapse_OO& watcher_synapse(IVP_OO_Watcher& w, int i) { return w.synapses[i]; }
    static IVP_U_FVector<IVP_Collision>& watcher_children(IVP_OO_Watcher& w) { return w.mindists; }
    static IVP_Real_Object*& watcher_object(IVP_Synapse_OO& s) { return s.object; }
    static IVP_OO_Watcher*& watcher_of(IVP_Synapse_OO& s) { return s.watcher; }

    // --- hull managers and their listeners ---
    static IVP_Hull_Manager_Base_Gradient& hull_gradient(IVP_Hull_Manager_Base& hm) { return hm; }
    static IVP_U_Min_List& hull_list(IVP_Hull_Manager_Base& hm) { return hm.sorted_synapses; }
    static unsigned int& listener_index(IVP_Listener_Hull& l) { return l.minlist_index; }

    // --- min lists ---
    static IVP_U_Min_List_Element* elements(IVP_U_Min_List& list) { return list.elems; }
    static unsigned short malloced_size(const IVP_U_Min_List& list) { return list.malloced_size; }

    // --- objects ---
    static IVP_Synapse_Real*& exact_synapses(IVP_Real_Object& o) { return o.exact_synapses; }
    static IVP_Synapse_Real*& invalid_synapses(IVP_Real_Object& o) { return o.invalid_synapses; }
    static IVP_Synapse_Friction*& friction_synapses(IVP_Real_Object& o) { return o.friction_synapses; }
    static IVP_Cache_Object*& cache_object(IVP_Real_Object& o) { return o.cache_object; }

    // --- the overlap tree ---
    static IVP_OV_Node*& ov_root(IVP_OV_Tree_Manager& t) { return t.root; }
    static IVP_ov_tree_hash* ov_hash(IVP_OV_Tree_Manager& t) { return t.hash_table; }
    static void delete_ov_node(IVP_OV_Node* node) { delete node; }   // the destructor is private

    // --- the object cache ring ---
    static int cache_count(const IVP_Cache_Object_Manager& m) { return m.n_cache_objects; }
    static int& cache_reuse_index(IVP_Cache_Object_Manager& m) { return m.reuse_loop_index; }
    static IVP_Time_CODE& cache_valid_until(IVP_Cache_Object& c) { return c.valid_until_time_code; }
    static int& cache_reference_count(IVP_Cache_Object& c) { return c.reference_count; }
    static IVP_Real_Object*& cache_owner(IVP_Cache_Object& c) { return c.object; }

    // --- contact points ---
    static IVP_Contact_Point*& cp_next(IVP_Contact_Point& cp) { return cp.next_dist_in_friction; }
    static IVP_Contact_Point*& cp_prev(IVP_Contact_Point& cp) { return cp.prev_dist_in_friction; }
    static IVP_Synapse_Friction& cp_synapse(IVP_Contact_Point& cp, int i) { return cp.synapse[i]; }
    static IVP_FLOAT& cp_inv_virt_mass(IVP_Contact_Point& cp) { return cp.inv_virt_mass_mindist_no_dir; }
    static bool cp_two_friction(const IVP_Contact_Point& cp) { return cp.two_friction_values != IVP_FALSE; }
    static void set_cp_two_friction(IVP_Contact_Point& cp, bool v) { cp.two_friction_values = v ? IVP_TRUE : IVP_FALSE; }
    static IVP_FLOAT* cp_span(IVP_Contact_Point& cp) { return cp.span_friction_s; }
    static IVP_Impact_Solver_Long_Term*& cp_tmp_info(IVP_Contact_Point& cp) { return cp.tmp_contact_info; }
    static IVP_FLOAT& cp_friction_factor(IVP_Contact_Point& cp) { return cp.real_friction_factor; }
    static IVP_FLOAT& cp_destroyed_energy(IVP_Contact_Point& cp) { return cp.integrated_destroyed_energy; }
    static IVP_FLOAT& cp_inv_triangle_det(IVP_Contact_Point& cp) { return cp.inv_triangle_det; }
    static IVP_FLOAT& cp_old_energy(IVP_Contact_Point& cp) { return cp.old_energy_dynamic_fr; }
    static IVP_FLOAT& cp_pressure(IVP_Contact_Point& cp) { return cp.now_friction_pressure; }
    static IVP_FLOAT& cp_gap(IVP_Contact_Point& cp) { return cp.last_gap_len; }
    static short& cp_keeper(IVP_Contact_Point& cp) { return cp.slowly_turn_on_keeper; }
    static IVP_CONTACT_POINT_BREAK_STATUS cp_status(const IVP_Contact_Point& cp) { return cp.cp_status; }
    static void set_cp_status(IVP_Contact_Point& cp, IVP_CONTACT_POINT_BREAK_STATUS s) { cp.cp_status = s; }
    static int& cp_pull(IVP_Contact_Point& cp) { return cp.has_negative_pull_since; }
    static IVP_Time& cp_recalc_time(IVP_Contact_Point& cp) { return cp.last_time_of_recalc_friction_s_vals; }
    static IVP_U_Float_Point& cp_contact_ws(IVP_Contact_Point& cp) { return cp.last_contact_point_ws; }
    static IVP_U_Float_Point& cp_normal_ws(IVP_Contact_Point& cp) { return cp.surf_normal_ws; }
    static IVP_Friction_System*& cp_system(IVP_Contact_Point& cp) { return cp.l_friction_system; }
    static void delete_contact_point(IVP_Contact_Point* cp) { delete cp; }   // the destructor is private
    // A friction synapse's status is protected; the contact point's
    // constructor sets it from the mindist handed in.
    static short friction_synapse_status(const IVP_Synapse_Friction& s) { return s.status; }
    static IVP_Synapse_Friction*& friction_next(IVP_Synapse_Friction& s) { return s.next; }
    static IVP_Synapse_Friction*& friction_prev(IVP_Synapse_Friction& s) { return s.prev; }

    // --- friction systems and pairs ---
    static IVP_Contact_Point*& fs_first(IVP_Friction_System& fs) { return fs.first_friction_dist; }
    static short& fs_obj_number(IVP_Friction_System& fs) { return fs.friction_obj_number; }
    static short& fs_dist_number(IVP_Friction_System& fs) { return fs.friction_dist_number; }
    static short& fs_complex_not_necessary(IVP_Friction_System& fs) { return fs.complex_not_necessary_number; }
    static IVP_Friction_Sys_Static& fs_static_handle(IVP_Friction_System& fs) { return fs.static_fs_handle; }
    static IVP_Friction_Sys_Energy& fs_energy_handle(IVP_Friction_System& fs) { return fs.energy_fs_handle; }
    static IVP_Environment*& fs_environment(IVP_Friction_System& fs) { return fs.l_environment; }
    static IVP_U_Vector<IVP_Contact_Point>& pair_dists(IVP_Friction_Core_Pair& p) { return p.fr_dists; }

    // --- environment ---
    static IVP_U_Vector<IVP_Core>& revive_list(IVP_Environment& env) { return env.core_revive_list; }
    static IVP_Time_CODE& time_code(IVP_Environment& env) { return env.current_time_code; }
    static IVP_Time_CODE& event_reference(IVP_Environment& env) { return env.mindist_event_timestamp_reference; }
    static IVP_Time& current_time(IVP_Environment& env) { return env.current_time; }
    static IVP_Time& time_of_last_psi(IVP_Environment& env) { return env.time_of_last_psi; }
    static IVP_Time& time_of_next_psi(IVP_Environment& env) { return env.time_of_next_psi; }
    static short& next_movement_check(IVP_Environment& env) { return env.next_movement_check; }
    static IVP_ENV_STATE& env_state(IVP_Environment& env) { return env.state; }
    static IVP_Time_Manager* time_manager(IVP_Environment& env) { return env.time_manager; }
    static IVP_Mindist_Manager* mindist_manager(IVP_Environment& env) { return env.mindist_manager; }
    static IVP_OV_Tree_Manager* ov_tree(IVP_Environment& env) { return env.ov_tree_manager; }
    static IVP_Sim_Units_Manager* units_manager(IVP_Environment& env) { return env.sim_units_manager; }
    static IVP_Cache_Object_Manager* cache_manager(IVP_Environment& env) { return env.cache_object_manager; }
    static IVP_U_Vector<IVP_Listener_Collision>& collision_listeners(IVP_Environment& env) { return env.collision_listeners; }

    // --- simulation units ---
    static void set_unit_type(IVP_Simulation_Unit& u, IVP_Movement_Type t) { u.sim_unit_movement_type = t; }
};
