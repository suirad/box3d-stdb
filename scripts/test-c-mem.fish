#!/usr/bin/env fish

# Extra arguments for every spacetime command. Empty runs against the default server; to use a
# throwaway `spacetime start --in-memory --listen-addr 127.0.0.1:3917` instead:
#   B3_SPACETIME_ARGS="-s http://127.0.0.1:3917 --anonymous" scripts/test-c-mem.fish
# An anonymous run cannot reset a database an earlier anonymous run created, so give each a
# new name with B3_DB.
set st_args (string split -n ' ' -- "$B3_SPACETIME_ARGS")
set DB box3d-memtest
set -q B3_DB; and set DB $B3_DB

# Runs from any directory: module paths below are relative to the repo root.
cd (status dirname)/..

spacetime publish $st_args -p examples/test-module $DB --delete-data=always --yes
or begin; echo "FAIL: publish failed"; exit 1; end

# awk NR==3 assumes ASCII-table header+sep+data; adjust if CLI output format changes
function _sql_val
    spacetime sql $st_args $DB $argv[1] | awk 'NR==3 {match($0, /[0-9]+/, a); print a[0]}'
end

function probe
    spacetime call $st_args $DB probe_mem "\"$argv[1]\""
end

function get_bytes
    _sql_val "select byte_count from mem_probe where label = '$argv[1]'"
end

function get_worlds
    _sql_val "select world_count from mem_probe where label = '$argv[1]'"
end

set pass 0
set fail 0

function assert_eq
    if test "$argv[2]" = "$argv[3]"
        echo "PASS: $argv[1] ($argv[2])"
        set -g pass (math $pass + 1)
    else
        echo "FAIL: $argv[1] — got $argv[2], expected $argv[3]"
        set -g fail (math $fail + 1)
    end
end

probe baseline
set b0 (get_bytes baseline)
set w0 (get_worlds baseline)

# make_world is row-only (no C allocation) — byte/world baselines are unaffected;
# the C world is built lazily by the first step.
spacetime call $st_args $DB make_world 100
spacetime call $st_args $DB step_world 100
probe after-create
set b1 (get_bytes after-create)
set w1 (get_worlds after-create)
assert_eq "worlds after create" $w1 (math $w0 + 1)
if test (math $b1 - $b0) -gt 0
    echo "PASS: bytes increased after create ($b1 > $b0)"
    set -g pass (math $pass + 1)
else
    echo "FAIL: bytes should increase after create ($b1 <= $b0)"
    set -g fail (math $fail + 1)
end

spacetime call $st_args $DB remove_world 100
probe after-destroy
assert_eq "bytes after destroy" (get_bytes after-destroy) $b0
assert_eq "worlds after destroy" (get_worlds after-destroy) $w0

# The checked constructors inside the module: their self-test (a jointed capsule arm, then every refusal)
# must pass, and must free everything it created.
if spacetime call $st_args $DB checked_selftest
    echo "PASS: checked_selftest"
    set -g pass (math $pass + 1)
else
    echo "FAIL: checked_selftest"
    set -g fail (math $fail + 1)
end
probe after-checked
assert_eq "bytes after checked_selftest" (get_bytes after-checked) $b0
assert_eq "worlds after checked_selftest" (get_worlds after-checked) $w0

# The keyed capsule and joint tier on WorldCtx: live ids on success, Err on a bad key or pair.
if spacetime call $st_args $DB keyed_selftest 500
    echo "PASS: keyed_selftest"
    set -g pass (math $pass + 1)
else
    echo "FAIL: keyed_selftest"
    set -g fail (math $fail + 1)
end
probe after-keyed
assert_eq "bytes after keyed_selftest" (get_bytes after-keyed) $b0
assert_eq "worlds after keyed_selftest" (get_worlds after-keyed) $w0

# A ragdoll from game-owned bone and joint tables. It hangs from a hook with no ground under
# it, so "every bone within reach of the hook" holds only while every joint does.
function ragdoll_cell
    spacetime sql $st_args $DB "select $argv[1] from ragdoll_probe where label = '$argv[2]'" \
        | awk 'NR==3 {gsub(/[ |]/, ""); print}'
end
spacetime call $st_args $DB make_world 400
spacetime call $st_args $DB spawn_ragdoll 400 4000 0 0 10
spacetime call $st_args $DB step_ragdolls 400 120
spacetime call $st_args $DB probe_ragdoll 400 '"hung"'
assert_eq "ragdoll bones mirrored" (ragdoll_cell bones hung) 11
assert_eq "ragdoll hangs by its joints" (ragdoll_cell hanging hung) true

# Shove a shin so the ragdoll is swinging, away from its spawn pose, then make the cached world
# stale. The rebuild must replay bones and joints from the tables onto the mirrored poses.
spacetime call $st_args $DB shove 400 4009 5
spacetime call $st_args $DB step_ragdolls 400 20
spacetime call $st_args $DB force_rebuild 400
spacetime call $st_args $DB step_ragdolls 400 240
spacetime call $st_args $DB probe_ragdoll 400 '"rebuilt"'
assert_eq "ragdoll bones after rebuild" (ragdoll_cell bones rebuilt) 11
assert_eq "ragdoll still jointed after rebuild" (ragdoll_cell hanging rebuilt) true

spacetime call $st_args $DB remove_ragdolls 400
probe after-ragdoll
assert_eq "bytes after ragdoll (capsules and joints freed)" (get_bytes after-ragdoll) $b0
assert_eq "worlds after ragdoll" (get_worlds after-ragdoll) $w0

# A body's first mirror row carries its definition's rotation and velocities, so a rotated
# static body is still rotated after a rebuild.
if spacetime call $st_args $DB spawn_row_selftest 700
    echo "PASS: spawn_row_selftest"
    set -g pass (math $pass + 1)
else
    echo "FAIL: spawn_row_selftest"
    set -g fail (math $fail + 1)
end
probe after-spawn-row
assert_eq "bytes after spawn_row_selftest" (get_bytes after-spawn-row) $b0
assert_eq "worlds after spawn_row_selftest" (get_worlds after-spawn-row) $w0

# the row must exist first: fail_rebuild's rebuild-Err path only runs on a cold rebuild
spacetime call $st_args $DB make_world 101
# reducer failure is expected; don't abort
spacetime call $st_args $DB fail_rebuild 101; or true
probe after-failed-rebuild
assert_eq "bytes after failed rebuild" (get_bytes after-failed-rebuild) $b0
assert_eq "worlds after failed rebuild" (get_worlds after-failed-rebuild) $w0

spacetime call $st_args $DB make_world 200
spacetime call $st_args $DB step_world 200
probe before-poison
set B1 (get_bytes before-poison)
set W1 (get_worlds before-poison)

spacetime call $st_args $DB poison_world 200
probe after-poison
assert_eq "bytes after poison (world still resident)" (get_bytes after-poison) $B1

spacetime call $st_args $DB step_world 200
probe after-repoison-rebuild
assert_eq "worlds after repoison rebuild (old leaked + new)" (get_worlds after-repoison-rebuild) (math $W1 + 1)

spacetime call $st_args $DB remove_world 200
probe final
set bf (get_bytes final)
set wf (get_worlds final)
assert_eq "worlds final (leaked slot persists)" $wf $W1
assert_eq "bytes final == B1 (leaked C world)" $bf $B1
echo "leaked bytes vs baseline: "(math $bf - $b0)" (deliberate bounded leak — one empty world's allocations, poisoned worlds are never destroyed)"

# Orphan reconcile: create_world + a failing step in ONE tx — the abort rolls the row back but
# the busy slot survives. The next with_world must forget it (leak, never destroy) then error.
probe before-orphan
set wo (get_worlds before-orphan)
set bo (get_bytes before-orphan)
spacetime call $st_args $DB make_and_fail 300; or true
spacetime call $st_args $DB step_world 300; or true
probe after-orphan
# +1 proves the forget: a wrongful b3DestroyWorld would return the count to baseline
assert_eq "worlds after orphan reconcile (forgotten, not destroyed)" (get_worlds after-orphan) (math $wo + 1)
assert_eq "bytes after orphan reconcile (one world leaked)" (math (get_bytes after-orphan) - $bo) (math $bf - $b0)

echo ""
echo "Results: $pass passed, $fail failed"
test $fail -eq 0
