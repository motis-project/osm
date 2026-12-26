#pragma once

#include <cstddef>
#include <atomic>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "utl/argument_helper.h"
#include "utl/parallel_for.h"

#include "osm/decoder.h"
#include "osm/inflate.h"
#include "osm/raw_reader.h"

namespace osm {

// `parallel_reader::run()`: decompress + decode the already-read PBF blocks
// (`pbf_.blocks_`) in parallel, producing one
// `Context` per block and handing them to `collect` in strict block (file)
// order.
//
// For each block, on some worker thread:
//   1. the block is inflated into a thread-local scratch buffer,
//   2. `decode_primitive` walks it, invoking `on_node_` / `on_way_` /
//      `on_rel_` for the requested primitive types with a freshly
//      constructed `Context&` as their first argument (`Context{}`, or
//      `Context{state}` with the worker thread's `per_thread_()` result),
//   3. `on_flush_(Context&)` runs once, after all of the block's primitives.
// The resulting `Context` is then moved to `collect_(Context&&, i)`, which is
// invoked single-threaded and in ascending block order. `progress_(i)` is
// invoked (unordered) as each block finishes decoding.
// With `run<relations::kAfterWays>()`, `on_rel_` runs in a second pass over
// the blocks from the first one with relations (sorted input: nodes, ways,
// relations), after `collect_` returned for all blocks: these blocks get a
// fresh `Context`, `on_flush_` and `collect_` (with the same block index)
// again.
//
// The handlers are set with `parallel_reader{pbf}.on_node(...)...`. Leave out
// (`osm::skip`) any primitive handler whose type should not be decoded at all;
// the block is then walked without touching those primitives. `on_flush_` and
// `progress_` are optional as well.
//
// `Context` (the type of `collect_`'s first parameter) is the caller's
// per-block state: the handlers accumulate the
// decoded data into it and it carries that data to `collect`. It must be
// default-constructible (or constructible from the per-thread state) and
// movable. The inflate/decode scratch
// (decompressor, decompressed bytes, string table) is owned by this function
// and reused per worker thread; the `Context` only holds what the caller
// needs downstream.
//
// Handler signatures (each receives the block's `Context&` first):
//   on_node_ (Context&, std::int64_t id, geo::latlng const& pos,
//             tag_range auto&& tags)
//   on_way_  (Context&, std::int64_t id, ref_range auto&& refs,
//             tag_range auto&& tags)
//   on_rel_  (Context&, std::int64_t id, member_range auto&& members,
//             tag_range auto&& tags)
//   on_flush_(Context&)
//   collect_ (Context&&) or collect_(Context&&, std::size_t i)
//   progress_(std::size_t i)
//   per_thread_() -> per-thread state, called once per worker thread
//
// `string_view`s handed to the primitive handlers point into the decoded
// block and stay valid until (and including) `on_flush`, but not in
// `collect` -- copy anything needed later into the `Context`, or derive the
// `Context` from `osm::block_owner`: it then takes over the decoded block
// after `on_flush` and the `string_view`s stay valid as long as the `Context`.
enum class relations { kInterleaved, kAfterWays };

struct block_owner {
  std::string block_;
};

template <typename PerThreadFn>
struct per_thread_state {
  using type = std::invoke_result_t<PerThreadFn&>;
};

template <>
struct per_thread_state<skip> {
  using type = skip;
};

template <typename NodeFn = skip,
          typename WayFn = skip,
          typename RelFn = skip,
          typename FlushFn = skip,
          typename CollectFn = skip,
          typename ProgressFn = skip,
          typename PerThreadFn = skip>
struct parallel_reader {
  template <typename F>
  auto on_node(F&& f) && {
    return parallel_reader<std::decay_t<F>, WayFn, RelFn, FlushFn, CollectFn,
                           ProgressFn, PerThreadFn>{pbf_,
                                                    std::forward<F>(f),
                                                    std::move(on_way_),
                                                    std::move(on_rel_),
                                                    std::move(on_flush_),
                                                    std::move(collect_),
                                                    std::move(progress_),
                                                    std::move(per_thread_)};
  }

  template <typename F>
  auto on_way(F&& f) && {
    return parallel_reader<NodeFn, std::decay_t<F>, RelFn, FlushFn, CollectFn,
                           ProgressFn, PerThreadFn>{pbf_,
                                                    std::move(on_node_),
                                                    std::forward<F>(f),
                                                    std::move(on_rel_),
                                                    std::move(on_flush_),
                                                    std::move(collect_),
                                                    std::move(progress_),
                                                    std::move(per_thread_)};
  }

  template <typename F>
  auto on_rel(F&& f) && {
    return parallel_reader<NodeFn, WayFn, std::decay_t<F>, FlushFn, CollectFn,
                           ProgressFn, PerThreadFn>{pbf_,
                                                    std::move(on_node_),
                                                    std::move(on_way_),
                                                    std::forward<F>(f),
                                                    std::move(on_flush_),
                                                    std::move(collect_),
                                                    std::move(progress_),
                                                    std::move(per_thread_)};
  }

  template <typename F>
  auto on_flush(F&& f) && {
    return parallel_reader<NodeFn, WayFn, RelFn, std::decay_t<F>, CollectFn,
                           ProgressFn, PerThreadFn>{pbf_,
                                                    std::move(on_node_),
                                                    std::move(on_way_),
                                                    std::move(on_rel_),
                                                    std::forward<F>(f),
                                                    std::move(collect_),
                                                    std::move(progress_),
                                                    std::move(per_thread_)};
  }

  template <typename F>
  auto collect(F&& f) && {
    return parallel_reader<NodeFn, WayFn, RelFn, FlushFn, std::decay_t<F>,
                           ProgressFn, PerThreadFn>{pbf_,
                                                    std::move(on_node_),
                                                    std::move(on_way_),
                                                    std::move(on_rel_),
                                                    std::move(on_flush_),
                                                    std::forward<F>(f),
                                                    std::move(progress_),
                                                    std::move(per_thread_)};
  }

  template <typename F>
  auto progress(F&& f) && {
    return parallel_reader<NodeFn, WayFn, RelFn, FlushFn, CollectFn,
                           std::decay_t<F>, PerThreadFn>{
        pbf_,
        std::move(on_node_),
        std::move(on_way_),
        std::move(on_rel_),
        std::move(on_flush_),
        std::move(collect_),
        std::forward<F>(f),
        std::move(per_thread_)};
  }

  template <typename F>
  auto per_thread(F&& f) && {
    return parallel_reader<NodeFn, WayFn, RelFn, FlushFn, CollectFn, ProgressFn,
                           std::decay_t<F>>{pbf_,
                                            std::move(on_node_),
                                            std::move(on_way_),
                                            std::move(on_rel_),
                                            std::move(on_flush_),
                                            std::move(collect_),
                                            std::move(progress_),
                                            std::forward<F>(f)};
  }

  template <relations R = relations::kInterleaved>
  void run() {
    using Context = std::remove_cvref_t<utl::first_argument<CollectFn>>;

    // A handler passed as `skip` means "don't decode this primitive type".
    constexpr auto read_nodes = !std::is_same_v<NodeFn, skip>;
    constexpr auto read_ways = !std::is_same_v<WayFn, skip>;
    constexpr auto read_relations = !std::is_same_v<RelFn, skip>;
    constexpr auto relations_after_ways = R == relations::kAfterWays;

    struct block_local {
      inflate decompressor_;
      std::string decompressed_;
      std::vector<std::string_view> strings_;
      std::optional<typename per_thread_state<PerThreadFn>::type> state_;
    };

    auto first_relation_block = std::atomic_size_t{pbf_.blocks_.size()};

    auto const parse_block = [&](block_local& local, std::size_t const i,
                                 auto const relations) -> Context {
      constexpr auto relation_phase = decltype(relations)::value;
      auto ctx = [&]() {
        if constexpr (std::is_same_v<PerThreadFn, skip>) {
          return Context{};
        } else {
          if (!local.state_.has_value()) {
            local.state_.emplace(per_thread_());
          }
          return Context{*local.state_};
        }
      }();
      local.decompressed_.resize(pbf_.blocks_[i].raw_size_);
      local.decompressor_.decompress(pbf_.blocks_[i].compressed_,
                                     local.decompressed_);
      // decode_primitive always calls the handlers with exactly three
      // arguments (id, position/refs/members, tags). Spelling that fixed
      // arity out -- rather than forwarding a variadic `auto&&...` pack --
      // matters for compile time: MSVC instantiates variadic generic lambdas
      // with pack-forwarding pathologically slowly, and these bridge lambdas
      // are instantiated once per parse pass.
      decode_primitive<read_nodes && !relation_phase,
                       read_ways && !relation_phase, read_relations>(
          local.decompressed_, local.strings_,
          [&](auto&& a, auto&& b, auto&& c) {
            on_node_(ctx, std::forward<decltype(a)>(a),
                     std::forward<decltype(b)>(b),
                     std::forward<decltype(c)>(c));
          },
          [&](auto&& a, auto&& b, auto&& c) {
            on_way_(ctx, std::forward<decltype(a)>(a),
                    std::forward<decltype(b)>(b), std::forward<decltype(c)>(c));
          },
          [&](auto&& a, auto&& b, auto&& c) {
            if constexpr (relation_phase || !relations_after_ways) {
              on_rel_(ctx, std::forward<decltype(a)>(a),
                      std::forward<decltype(b)>(b),
                      std::forward<decltype(c)>(c));
            } else {
              auto first = first_relation_block.load();
              while (i < first &&
                     !first_relation_block.compare_exchange_weak(first, i)) {
              }
            }
          });
      if constexpr (!std::is_same_v<FlushFn, skip>) {
        on_flush_(ctx);
      }
      if constexpr (std::is_base_of_v<block_owner, Context>) {
        ctx.block_ = std::move(local.decompressed_);
      }
      return ctx;
    };

    auto const ordered_collect = [&](std::size_t const i, Context&& ctx) {
      if constexpr (std::is_invocable_v<CollectFn&, Context&&, std::size_t>) {
        collect_(std::move(ctx), i);
      } else {
        collect_(std::move(ctx));
      }
    };

    auto const parse = [&](block_local& local, std::size_t const i) {
      return parse_block(local, i, std::false_type{});
    };
    if constexpr (std::is_same_v<ProgressFn, skip>) {
      utl::parallel_ordered_collect_threadlocal<block_local>(
          pbf_.blocks_.size(), parse, ordered_collect);
    } else {
      utl::parallel_ordered_collect_threadlocal<block_local>(
          pbf_.blocks_.size(), parse, ordered_collect, progress_);
    }

    if constexpr (read_relations && relations_after_ways) {
      auto const first = first_relation_block.load();
      utl::parallel_ordered_collect_threadlocal<block_local>(
          pbf_.blocks_.size() - first,
          [&](block_local& local, std::size_t const j) {
            return parse_block(local, first + j, std::true_type{});
          },
          [&](std::size_t const j, Context&& ctx) {
            ordered_collect(first + j, std::move(ctx));
          });
    }
  }

  pbf_file const& pbf_;
  NodeFn on_node_{};
  WayFn on_way_{};
  RelFn on_rel_{};
  FlushFn on_flush_{};
  CollectFn collect_{};
  ProgressFn progress_{};
  PerThreadFn per_thread_{};
};

}  // namespace osm
