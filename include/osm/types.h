#pragma once

#include <concepts>
#include <cstdint>
#include <ranges>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "ankerl/cista_adapter.h"

#include "cista/containers/anon_vec.h"
#include "cista/containers/vector.h"
#include "cista/containers/vecvec.h"
#include "cista/strong.h"

#include "geo/fixed_latlng.h"

#include "osm/varint.h"

namespace osm {

enum class member_type : std::uint32_t { kNode, kWay, kRelation };
using object_id_type = std::int64_t;
using location = geo::fixed_latlng;

using way_idx_t = cista::strong<std::uint32_t, struct _way_idx>;

template <typename K, typename V>
using vector_map = cista::raw::vector_map<K, V>;

template <typename K, typename V, typename SizeType = cista::base_t<K>>
using vecvec = cista::raw::vecvec<K, V, SizeType>;

template <typename K, typename V, typename SizeType = cista::base_t<K>>
using anon_vecvec =
    cista::basic_vecvec<K, cista::anon_vec<V>, cista::raw::vector<SizeType>>;

template <typename K, typename V>
using hash_map = cista::raw::ankerl_map<K, V>;

struct node {
  // Use the qualified geo type inside the struct to avoid colliding with the
  // `location()` method name in class scope.
  geo::fixed_latlng location() const noexcept { return node_loc_; }
  object_id_type id() const noexcept { return id_; }
  node& set_location(geo::fixed_latlng const& l) noexcept {
    node_loc_ = l;
    return *this;
  }

  object_id_type id_;
  geo::fixed_latlng node_loc_;
};

struct node_ref {
  constexpr object_id_type ref() const { return ref_id_; }
  geo::fixed_latlng const& location() const noexcept { return loc_; }
  geo::fixed_latlng& location() noexcept { return loc_; }
  void set_location(geo::fixed_latlng l) { loc_ = l; }

  object_id_type ref_id_;
  geo::fixed_latlng loc_;
};

template <typename T>
concept tag_range = std::ranges::input_range<T> &&
                    requires(std::ranges::range_reference_t<T> t) {
                      {
                        std::get<0>(t)
                      } -> std::convertible_to<std::string_view>;
                      {
                        std::get<1>(t)
                      } -> std::convertible_to<std::string_view>;
                    };

template <typename T>
concept ref_range =
    std::ranges::input_range<T> &&
    std::convertible_to<std::ranges::range_reference_t<T>, object_id_type>;

template <typename T>
concept member_range = std::ranges::input_range<T> &&
                       requires(std::ranges::range_reference_t<T> m) {
                         {
                           std::get<0>(m)
                         } -> std::convertible_to<object_id_type>;
                         {
                           std::get<1>(m)
                         } -> std::convertible_to<std::string_view>;
                         { std::get<2>(m) } -> std::convertible_to<member_type>;
                       };

struct way {
  way() = default;

  way(object_id_type const way_id, std::vector<node_ref> refs)
      : id_{way_id}, node_refs_{std::move(refs)} {}

  way(object_id_type const way_id, ref_range auto&& refs) : id_{way_id} {
    for (auto const ref : refs) {
      node_refs_.emplace_back(node_ref{ref, {}});
    }
  }

  std::vector<node_ref>& nodes() { return node_refs_; }
  std::vector<node_ref> const& nodes() const { return node_refs_; }
  bool ends_have_same_id() const noexcept {
    return nodes().front().ref() == nodes().back().ref();
  }

  object_id_type id_;
  std::vector<node_ref> node_refs_;
};

template <typename Members>
struct relation {
  constexpr Members members() const { return members_; }

  object_id_type id_;
  Members members_;
};

struct relation_member {
  object_id_type ref_;
  std::string role_;
  member_type type_;
};

struct owned_relation {
  template <typename Members, typename Tags>
  owned_relation(object_id_type const id, Members&& members, Tags&& tags)
      : id_{id} {
    for (auto const& [ref, role, type] : members) {
      members_.push_back(relation_member{
          .ref_ = ref, .role_ = std::string{role}, .type_ = type});
    }
    for (auto const& [key, value] : tags) {
      tags_.emplace_back(key, value);
    }
  }

  object_id_type id_;
  std::vector<relation_member> members_;
  std::vector<std::pair<std::string, std::string>> tags_;
};

}  // namespace osm
