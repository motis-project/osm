#pragma once

#include <cassert>
#include <iostream>
#include <vector>

#include "fmt/ostream.h"

#include "utl/helpers/algorithm.h"

#include "assembler/assembler_types.h"
#include "assembler/state.h"

namespace osm {

struct assembly {
  explicit assembly(std::ostream* pr = nullptr, bool debug_flag = false)
      : state_{pr, debug_flag} {}

  // Definition of helper functions as members:
  std::uint32_t add_new_ring_complex(slocation const& node);
  std::uint32_t add_new_ring(slocation const& node);
  bool create_rings_complex_case();
  node_ref_segment* get_next_segment(location const& location);
  std::vector<location_to_ring_map> create_location_to_ring_map(
      open_ring_its_type& open_ring_its);
  void merge_two_rings(open_ring_its_type& open_ring_its,
                       location_to_ring_map const& m1,
                       location_to_ring_map const& m2);
  bool try_to_merge(open_ring_its_type& open_ring_its);
  proto_ring* find_enclosing_ring(node_ref_segment* segment);
  void find_inner_outer_complex();
  void find_inner_outer_complex(proto_ring* ring);
  bool join_connected_rings(open_ring_its_type& open_ring_its);

  bool create_rings();
  bool create_area(polygon_area& out_buffer);
  bool assembling_area_from_way(way const& w, polygon_area& out_buffer);

  /**
   * Assemble an area from the given relation and its members.
   * The resulting area is put into the out_buffer.
   * @returns false if there was some kind of error building the
   *          area(s), true otherwise.
   */
  template <typename Members>
  bool assembling_area_from_relation(relation<Members> const& relation,
                                     std::vector<way const*> const& ways,
                                     polygon_area& out_buffer) {
    assert(relation.members().size() >= ways.size());

    if (relation.members().empty()) {
      ++state_.stats_.no_way_in_mp_relation_;
      return false;
    }
    ++state_.stats_.from_relations_;
    state_.stats_.invalid_locations_ =
        state_.segment_list_.extract_segments_from_ways(
            state_.problem_reporter_, state_.stats_.duplicate_nodes_,
            state_.stats_.duplicate_ways_, relation, ways);

    if (state_.stats_.invalid_locations_ > 0) {
      return false;
    }
    state_.stats_.member_ways_ = ways.size();

    if (state_.stats_.member_ways_ == 1) {
      ++state_.stats_.single_way_in_mp_relation_;
    }

    if (state_.debug_) {
      fmt::println(
          std::cerr,
          "\nAssembling relation {}containing {} way members with {} nodes",
          relation.id_, ways.size(), state_.segment_list_.size());
    }
    auto const okay = create_area(out_buffer);
    auto const found_it =
        utl::find(state_.segment_list_.relations_missing_ways_, relation.id_);
    if (found_it != state_.segment_list_.relations_missing_ways_.end()) {
      out_buffer.missing_flag_ = true;
    }
    if (okay) {
      out_buffer.pa_stats_ = state_.stats_;
    }
    if (state_.debug_) {
      fmt::println(std::cerr, "Done: {}", relation.id_);
      state_.stats_.print_stats();
    }
    return okay;
  }

  state state_;
};

}  // namespace osm
