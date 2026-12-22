# SCANDEF data model and import specification

A `SCANCHAINS` record describes two chain endpoints and groups of scan
occurrences. **Preserve the group boundaries.** Flattening all members into a
single path would impose an order on independently movable groups.

OpenROAD uses two representations. The DEF parser holds names and optional
attributes for one record. The reader resolves those names against a design
block and builds six persistent OpenDB classes. This specification covers
both representations and the conversion between them. It describes the
current implementation, including what it loses on DEF export. Sections
marked **Standalone** propose contracts for an independent implementation.

## Persistent object graph

The filled diamond marks ownership. An arrow marks a reference. Multiplicities
include construction and editing states. In a complete import, each occurrence
belongs to exactly one list and each chain has one partition.

```mermaid
classDiagram
    dbBlock "1" *-- "1" dbDft
    dbBlock "1" *-- "0..*" dbScanInst
    dbDft "1" *-- "0..*" dbScanChain
    dbDft "1" *-- "0..*" dbScanPin
    dbScanChain "1" *-- "0..*" dbScanPartition
    dbScanPartition "1" *-- "0..*" dbScanList
    dbScanList "0..1" --> "0..*" dbScanInst : ordered members
    dbScanInst "0..*" --> "1" dbInst : design instance
    dbScanChain --> dbScanPin : endpoints and controls
    dbScanInst --> dbScanPin : access and enable
    dbScanPin --> "0..1" dbBTerm : block port
    dbScanPin --> "0..1" dbITerm : instance terminal
```

The two terminal alternatives are mutually exclusive. The design owns its
instances and terminals independently of the scan data. Reading the section
does not create instances, connect nets, or prove that the specified path
matches the wiring.

The [public API](../../odb/include/odb/db.h) and
[scan schemas](../../odb/src/codeGenerator/schema/scan) define the types.
The diagrams below use logical field names. `Id` denotes a reference in the
appropriate owner's table. `Optional` denotes an unset value, represented by
a zero ID for an unassigned OpenDB reference. Do not call pin getters on
unset IDs. They dereference the pin table directly.

### 1. dbDft — block-level scan data

```mermaid
classDiagram
    class dbDft {
        bool scanInserted
        +isScanInserted() bool
        +setScanInserted(bool value)
        +getScanChains() ChainSet
        +reset()
    }
    dbDft "1" *-- "0..*" dbScanChain
    dbDft "1" *-- "0..*" dbScanPin
```

- [dbBlock](../../odb/src/db/dbBlock.cpp) creates its DFT object during
  initialization. `getDft()` returns that object even when the chain and pin
  tables are empty.
- `scanInserted` defaults to `false`. The SCANDEF reader leaves it unchanged.
  Test for imported chains by inspecting the chain collection.
- [reset()](../../odb/src/db/dbDft.cpp) notifies observers via
  `inDbDftPreReset`, gathers occurrences reachable through the lists, removes
  matching reverse index entries, destroys those occurrences and their
  properties, clears the flag, and clears the pin and chain tables. The
  block and its design instances survive. A detached occurrence is outside
  this traversal. Finish moves before reset to avoid stale pin references.

### 2. dbScanChain — endpoints and controls

```mermaid
classDiagram
    class dbScanChain {
        string name
        Optional~PinId~ scanIn
        Optional~PinId~ scanOut
        Optional~PinId~ scanEnable
        Optional~PinId~ testMode
        string testModeName
        +create(dbDft owner) dbScanChain
        +getScanPartitions() PartitionSet
    }
    dbScanChain "1" *-- "0..*" dbScanPartition
    dbScanChain --> dbScanPin : four roles
```

[create()](../../odb/src/db/dbScanChain.cpp) allocates a new chain. Strings
start empty and pin roles start unset. Names are labels. Creation does not
look up or merge a chain with an equal name.

| Field | Meaning | SCANDEF source |
| --- | --- | --- |
| `name` | Chain label | Token after `-` |
| `scanIn` | Driver at the start of the scan path | `START` |
| `scanOut` | Load at the end of the scan path | `STOP` |
| `scanEnable` | Control for shifting | Unset by the reader |
| `testMode`, `testModeName` | Test-mode terminal and mode label | Unset and empty |

Each pin setter accepts either terminal type. A successfully imported chain
has both endpoints. Its endpoint roles are independent of the access pins on
its first and last occurrences.

### 3. dbScanPartition — compatibility group

```mermaid
classDiagram
    class dbScanPartition {
        string name
        +create(dbScanChain owner) dbScanPartition
        +getName() string
        +setName(string name)
        +getScanLists() ListSet
    }
    dbScanPartition "1" *-- "0..*" dbScanList
```

A [partition](../../odb/src/db/dbScanPartition.cpp) groups lists whose
members can be considered together, for example because they have compatible
clocks, edges, and supply voltages. It stores a name (initially empty) and
a collection of lists. It performs no compatibility check. Equal labels
can occur on distinct partitions, including partitions in different chains.

The API permits several partitions per chain. The reader creates exactly
one per record, copies `partitionName()`, and ignores `partitionMaxBits()`.
There is no persistent capacity field or capacity check. See the missing
partition caveat under [Import errors](#import-errors).

### 4. dbScanList — one movable group

```mermaid
classDiagram
    class dbScanList {
        Optional~ScanInstId~ firstScanInst
        +create(dbScanPartition owner) dbScanList
        +add(dbInst inst) dbScanInst
        +getScanInsts() OrderedSequence
        +clear()
    }
    dbScanList "0..1" --> "0..*" dbScanInst : in traversal order
```

| Member count | Interpretation |
| --- | --- |
| 0 | Empty during construction, after detaching, or after a failed lookup |
| 1 | One floating occurrence, also the representation of a singleton `ORDERED` |
| 2 or more | One ordered sequence, traversed from scan-in toward scan-out |

There is no stored `FLOATING`/`ORDERED` tag. The order **within** a list
encodes the constraint. Iteration order **between** lists does not imply a
required connection between them.

[add(inst)](../../odb/src/db/dbScanList.cpp) allocates an occurrence and
prepends it. The list starts with a null head. The
[iterator](../../odb/src/db/dbScanListScanInstItr.cpp) follows `next` until
ID zero. Its `reverse()` swaps next and previous links and updates the head.
`clear()` sets only the head to zero. It leaves the occurrences, their old
links, and the instance index intact.

**Standalone.** An ordered vector of occurrence IDs is sufficient. To move
members, save the IDs, detach the source sequence, and attach each ID once.
When using a prepend operation, insert in reverse target order. With an
append operation, insert in target order. Reject duplicate membership,
cycles, and cross-block moves.

### 5. dbScanInst — one occurrence of a design instance

```mermaid
classDiagram
    class dbScanInst {
        InstId inst
        uint32 bits
        Optional~AccessPins~ accessPins
        Optional~PinId~ scanEnable
        string scanClock
        ClockEdge clockEdge
        Optional~ScanInstId~ next
        Optional~ScanInstId~ prev
        +create(dbScanList list, dbInst inst) dbScanInst
        +insertAtFront(dbScanList list)
        +getInst() dbInst
        +getAccessPins() AccessPins
        +setAccessPins(AccessPins pair)
    }
    class AccessPins {
        Terminal scanIn
        Terminal scanOut
    }
    class ClockEdge {
        <<enumeration>>
        Rising
        Falling
    }
    dbScanInst "0..*" --> "1" dbInst
    dbScanInst *-- "0..1" AccessPins
    dbScanInst --> ClockEdge
```

| Field | Initial state | Meaning after successful import |
| --- | --- | --- |
| `inst` | Required at creation | Existing instance resolved in this block |
| `bits` | 0 | Shift length, explicit or inferred, including zero |
| `accessPins` | Both unset | Ordered pair of resolved input and output pins on `inst` |
| `scanEnable` | Unset | Unchanged, even when `bits > 0` |
| `scanClock` | Empty string | Unchanged, a clock name when supplied by another producer |
| `clockEdge` | `Rising` (0), alternative `Falling` (1) | Unchanged, no edge inference |
| `next`, `prev` | Null links | Adjacent occurrences, null at the corresponding ends |

[create()](../../odb/src/db/dbScanInst.cpp) uses the design instance's
block to allocate the occurrence and update the reverse index.
`insertAtFront()` links it into the list. Only the combined `list.add()`
does both in one call. The public `AccessPins` pair carries terminal variants.
The stored pair contains two scan pin IDs.

One instance can expose multiple scan paths, for example through distinct
pin pairs on a macro. Give each occurrence its own identity, bits, and pins.
[dbInst::getScanInst()](../../odb/src/db/dbInst.cpp) returns a single
indexed occurrence or null. Each creation overwrites the entry for that
instance. Enumerate lists to recover all occurrences. OpenDB rejects
destruction of an instance with an indexed scan occurrence.

**Standalone.** Use an instance-to-occurrence multimap if all paths must
be discoverable by instance. Preserve occurrence IDs across moves. Never
derive the bit count from whether the enable is present.

### 6. dbScanPin — typed terminal reference

```mermaid
classDiagram
    class dbScanPin {
        TerminalId pin
        +create(dbDft owner, Terminal term) dbScanPin
        +setPin(Terminal term)
        +getPin() Terminal
    }
    dbScanPin --> "0..1" dbBTerm : block port
    dbScanPin --> "0..1" dbITerm : instance pin
```

[dbScanPin](../../odb/src/db/dbScanPin.cpp) stores exactly one tagged
alternative, `BTermId` or `ITermId`. The tag selects the owning block's
terminal table. IDs from the two tables may coincide numerically. The API
returns the corresponding typed terminal. Setting a chain pin, occurrence
enable, or access pair creates fresh wrappers in the DFT pin table. Wrapper
identity does not determine terminal equality.

**Standalone.** A value type `Port(portId) | InstancePin(instId, pinId)`
can replace the wrapper table. Keep absence separate from the two valid
alternatives. Use stable references within one design and compare by tag
and target. A name-based serializer must retain the instance qualifier for
an instance pin.

## Parser representation

The [DEF grammar](../../odb/src/def/def/def.y) builds
[defiScanchain and defiOrdered](../../odb/src/def/def/defiScanchain.hpp).
The following diagram groups parallel arrays into logical records.
`Member` and `Endpoint` are suggested value types for an independent parser.

```mermaid
classDiagram
    class defiScanchain {
        string name
        Optional~string~ partitionName
        int partitionMaxBits
        Optional~string~ commonInPin
        Optional~string~ commonOutPin
        +floating() MemberSequence
        +numOrderedLists() int
        +ordered(int index) MemberSequence
    }
    class Endpoint {
        string instanceOrPIN
        string pin
    }
    class defiOrdered {
        +num() int
        +inst() Names
        +in() Names
        +out() Names
        +bits() Integers
    }
    class Member {
        string instance
        Optional~string~ inPin
        Optional~string~ outPin
        int bits
    }
    defiScanchain *-- "0..1" Endpoint : start
    defiScanchain *-- "0..1" Endpoint : stop
    defiScanchain *-- "0..*" Member : floating
    defiScanchain *-- "0..*" defiOrdered : ordered groups
    defiOrdered *-- "0..*" Member : sequence
```

- `defiScanchain` holds one chain. All `FLOATING` clauses append to a single
  sequence. Each `ORDERED` clause starts a new `defiOrdered`. The parser
  retains order within each category and loses their original interleaving.
- `defiOrdered` holds one group. For both kinds of sequence, index `i`
  across the four arrays selects one instance name, optional input and
  output names, and a signed bit count. Missing pins use null pointers.
  Missing `BITS` and `MAXBITS` use `-1`. Zero is an explicit value.
- [setName()](../../odb/src/def/def/defiScanchain.cpp) clears the previous
  record. Resolve or copy parser-owned strings and arrays during the callback.
  The next record must start without inherited defaults.

## How definReader builds the graph

[definReader.cpp](../../odb/src/defin/definReader.cpp) contains the
registration, callbacks, lookup helpers, and final error handling.
The conversion below describes successful input. The failure paths follow
separately.

1. `createBlock()` registers `defrSetScanchainsStartCbk` and
   `defrSetScanchainCbk` for `DEFAULT` and `INCREMENTAL` reads. A floorplan
   read skips these registrations. Both callbacks require a current block
   via `CHECKBLOCK`.
2. At `SCANCHAINS n ;`, `scanchainsStartCallback` ignores the declared
   count. It performs no reservation or count validation. There is no
   reader callback to finalize the section at `END SCANCHAINS`.
3. At each record's terminating semicolon, `scanchainsCallback` gets
   `block.getDft()`, creates and names a chain, then creates and names its
   partition. It does not reset existing data or deduplicate records.
   Reading the same section incrementally again appends more chains.
4. `findScanTerm` resolves both endpoints. Only after both succeed does the
   reader call `setScanIn` and `setScanOut`. The terminal variant selects
   the appropriate setter overload.
5. The reader creates one list per floating member, then one list per
   nonempty ordered group. It calls `populateScanInst` for each member.
   After each ordered group, it reverses the list if the iterator reports
   both `reversible()` and `orderReversed()`. This compensates for head
   insertion exactly once.

### Design lookup contract

An independent implementation needs four queries on the current design.
All lookups must resolve in the same block.

| Input or query | OpenDB operation | Result |
| --- | --- | --- |
| `START PIN p` or `STOP PIN p` | `block.findBTerm(p)` | Block port |
| Instance name `u` | `block.findInst(u)` | Design instance |
| `START u p`, `STOP u p`, or a member pin | `inst.findITerm(p)` | Terminal on that instance |
| Missing member `BITS` | `inst.getMaster().isSequential()` | Boolean for the default length |

`findScanTerm` also takes the port branch for a null instance name. The
literal comparison with `"PIN"` is case-sensitive. The grammar supplies an
empty pin string if the second token is omitted. The reader does not infer
an endpoint from `COMMONSCANPINS`.

### Member conversion

The following pseudocode uses append semantics and assumes valid records.
Each `require` checks for presence, so a bit count of zero is valid.

```text
populate(list, member, record):
    inst = require(findInst(member.instance))
    occurrence = list.appendNewOccurrence(inst)

    inName  = member.inPin  if present else record.commonInPin
    outName = member.outPin if present else record.commonOutPin
    input  = require(findITerm(inst, require(inName)))
    output = require(findITerm(inst, require(outName)))
    occurrence.accessPins = (input, output)

    if member.bits != -1:
        occurrence.bits = member.bits
    else:
        occurrence.bits = 1 if isSequential(inst.master) else 0

for member in record.floating:
    populate(partition.newList(), member, record)
for group in record.orderedGroups:
    if group.size > 0:
        list = partition.newList()
        for member in group:
            populate(list, member, record)
```

`findScanITerm` chooses each direction independently. An explicit pin that
fails lookup is an error even if the common name would resolve.
`calculateBitsForCellInScandef` treats only `-1` as missing. The final
setter accepts `uint32_t`. No check against `MAXBITS`, pin direction, or net
connectivity occurs here.

### Import errors

[definReader::error](../../odb/src/defin/definReader.cpp) logs a warning
and increments the error count. The callbacks mutate the database as they
go. They provide no per-chain rollback.

| Condition | Reader behavior |
| --- | --- |
| No current block | `CHECKBLOCK` warns and returns `PARSE_ERROR`. |
| Named endpoint cannot be resolved | The chain and partition already exist. Neither endpoint is assigned. The callback skips all members and returns `PARSE_ERROR`, or `PARSE_OK` with continuation enabled. |
| Member instance cannot be resolved | The helper reports the error and returns before adding an occurrence. The allocated list can remain empty. |
| Member pin cannot be resolved | The occurrence is already linked. The helper attempts both directions and returns before setting the pair or bits if either fails. |
| Member helper returns after a reported error | The loops continue. At the end of the read, a nonzero parser result or accumulated errors trigger ODB-0421 in strict mode or warning ODB-0149 with continuation enabled. |

Absent clauses need separate handling. The parser can return a null
`partitionName()`, but the reader passes it directly to a string setter.
It also calls `start()` and `stop()` without testing `hasStart()` or
`hasStop()`. Missing member names can reach diagnostic formatting as null
pointers. These paths have no reliable empty-name fallback or guarantee of
a recoverable diagnostic.

**Standalone.** Validate both endpoint pairs before lookup. Represent an
omitted partition as one unnamed partition if supporting that input.
Validate explicit lengths in the range 0 through 4,294,967,295 before
unsigned conversion. Build a temporary chain, including its occurrences,
pins, and index updates. Publish it only after validation succeeds.
In a tolerant mode, discard the invalid record, report the chain, member,
and failed field, and continue at the next record.

## Worked example and acceptance checks

Replace the section in [parser_test.def](../../odb/test/data/parser_test.def)
with this fragment and use [gscl45nm.lef](../../odb/test/data/gscl45nm.lef).
The referenced `DFFPOSX1` instances are sequential. This example tests
lookup and grouping independently of the physical wiring.

```def
SCANCHAINS 1 ;
- C0
  + PARTITION P0 MAXBITS 16
  + START PIN inp0
  + COMMONSCANPINS ( IN D ) ( OUT Q )
  + ORDERED
    _d3_ ( BITS 2 )
    _d4_ ( OUT Q )
  + FLOATING
    _d2_ ( BITS 0 )
    _d5_ ( IN D )
  + ORDERED
    _d6_ ( IN D ) ( OUT Q ) ( BITS 1 )
    _d7_ ( BITS 1 )
  + STOP _d1_ Q ;
END SCANCHAINS
```

On a fresh block, expect `scanInserted == false`, one chain `C0`, one
partition `P0`, and six occurrences. The endpoints are `Port(inp0)` and
`InstancePin(_d1_, Q)`. Every member resolves to its own `(D, Q)` pair.
The reader creates 14 pin wrappers, two for the chain and two per member.

| List in creation order | Members in traversal order | Bits | Reason |
| --- | --- | --- | --- |
| 1 | `_d2_` | 0 | Explicit zero overrides the sequential default |
| 2 | `_d5_` | 1 | Inferred from the master |
| 3 | `_d3_`, `_d4_` | 2, 1 | Explicit length followed by an inferred length |
| 4 | `_d6_`, `_d7_` | 1, 1 | Separate ordered group |

To inspect the lists, save the modified design as `in.def` in a temporary
directory. Save this script there as `inspect.tcl` and run
`openroad -no_init -exit /path/to/inspect.tcl` from the repository root.
Each output row contains the instance names and bit counts of one list.

```tcl
set dir [file dirname [info script]]
read_lef openroad/odb/test/data/gscl45nm.lef
read_def $dir/in.def
set dft [[ord::get_db_block] getDft]
puts "inserted=[$dft isScanInserted]"
foreach chain [$dft getScanChains] {
  foreach part [$chain getScanPartitions] {
    foreach group [$part getScanLists] {
      set row {}
      foreach member [$group getScanInsts] {
        lappend row [list [[$member getInst] getName] [$member getBits]]
      }
      puts $row
    }
  }
}
write_def $dir/out.def
```

For a second pass, copy just the `SCANCHAINS` section from `out.def` into
the temporary `in.def` in place of the example section. Run the script in
a fresh process. This isolates the scan data from changes to other sections
during DEF export.

Additional checks for a standalone implementation follow.

| Variation | Expected result |
| --- | --- |
| Change common input to a nonexistent name and keep a member's explicit `IN D` | That member still resolves its input. Members relying on the common input fail. |
| Omit `BITS` on a combinational instance with valid pins | The occurrence remains in its list with length zero. |
| Reference the same macro twice with different pin pairs | Two distinct occurrences refer to one design instance. |
| Clear and rebuild a list using saved IDs | Order follows the new sequence. Occurrence identity, access pins, and lengths survive. |
| Reset after all occurrences are attached | No chains or indexed occurrences remain. The design instances still exist. |

## Persistence and engine boundaries

OpenDB [block serialization](../../odb/src/db/dbBlock.cpp) stores the
occurrence table, DFT data, and reverse index. A standalone snapshot can
store the hierarchy, ordered lists of IDs, occurrence records, tagged
terminal references, and the flag. Rebuild links and indexes on load.
Preserve the selected occurrence ID separately if exact single-entry
reverse lookup behavior matters after moves.

[writeScanChains()](../../odb/src/defout/defout_impl.cpp) produces a
lossy DEF representation. In the example, it emits both singletons under
one `FLOATING` clause and both ordered groups under **one** `ORDERED`
clause. Reading that output yields three lists. The explicit zero and two
both become one when the reader infers their lengths again.

- The writer expands member pin names and omits `COMMONSCANPINS`, `BITS`,
  `MAXBITS`, and the extra control and clock metadata.
- It selects a clause by list size and emits a new keyword only when the
  category changes. A singleton ordered group loses its original kind.
- For a chain with multiple partitions, it emits one record per partition
  with suffixes `_0`, `_1`, and so on. The header counts chains, so its
  count can differ from the number of emitted records.

**Standalone.** For faithful DEF regeneration, retain the original clause
sequence, group kinds and boundaries, partition presence and capacity,
common pins, and explicit versus inferred member values before normalization.

The [DFT engine](../src/Dft.cpp) is another producer. `Dft::writeToOdb()`
resets the DFT data, creates one partition named `default` and one list per
chain, writes cell enable and clock metadata, and sets `scanInserted` to
true. The SCANDEF reader never calls this routine. The engine's
`singleScanList` check excludes multi-partition and multi-list chains from
scan optimization. [OdbScanCellAdapter](../src/optimizer/OdbScanCellAdapter.cpp)
exposes an occurrence's instance, bits, and access pins to the engine.

Repository checks include [creation and reset tests](../../odb/test/cpp/scan/TestScanChain.cpp),
[full DEF import and export](../../odb/test/def_parser.tcl), and
[incremental SCANDEF import](../test/scandef_sky130.tcl).
