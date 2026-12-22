# DFT data model spec

The spec for DFT data model in the NDM, including:

- The necessary class modeling for the SCAN DESIGN
- Usage example
- Test plan

## Background

Scan insertion makes a chip testable, but it is done before placement. When the synthesis or DFT tool stitches flip-flops into scan chains, it has no idea where those flops will end up on the die, so it connects them in an order that **makes sense logically, not physically**.

After placement, consecutive flops in a chain can sit hundreds of microns apart, and the scan wires zig-zag across the block, **wasting routing tracks and adding congestion**. **Scan chain reordering** fixes this by **reconnecting the scan path in an order that follows the placement**, while keeping the chains valid for test.

## sacnDEF

The APR tool cannot reorder scan chains just by looking at the netlist, because it cannot tell which connections are scan connections that may move and which are fixed. That information comes from the DFT tool as a scan DEF, **a DEF file with a SCANCHAINS section**.

```text
VERSION 5.8 ;
DIVIDERCHAR "/" ;
BUSBITCHARS "[]" ;
DESIGN scan_inserted_design ;

SCANCHAINS 2 ;

- chain_0
+ START PIN scan_in_1_top
+ FLOATING
  my_bank1 ( IN scan_in_1 ) ( OUT outputs_32[31] )
+ PARTITION clk1
+ STOP PIN outputs_32_top[31] ;

- chain_1
+ START PIN scan_in_2_top
+ FLOATING
  my_bank2 ( IN scan_in_2 ) ( OUT outputs_64[63] )
+ PARTITION clk2
+ STOP PIN outputs_64_top[63] ;


END SCANCHAINS
END DESIGN

```
## DFT Data Model

The first phase covers the SCANDEF `SCANCHAINS` section. The model
describes each chain's endpoints, the scan paths through its cells, and
which cells must stay together during reordering.

**Phase 1 design freeze.** The responsibilities and core attributes of
`ScanManager`, `ScanChain`, `ScanPartition`, `ScanList`, `ScanInst`, and
`ScanPin` are frozen as specified below. Changes to this scope require review.

## design principal

### Managed objects

- first class object within data model, which means data model manage its storage/lifetime
- provides ID-based reference
- most likely be a named object, a named object would be referred by user or external client during data in/out
- since the object can be referred by anyone, notification on create/destroy/modification will be needed

### Unmanaged objects

- data member of first class object
- attribute/property

## class hierarchy

The diagram follows a chain down to a single scan path through a cell.
Both chains and cells use `ScanPin` to identify their terminals.
`Optional` means the value can be omitted.

```mermaid
classDiagram
    class ScanManager {
        ScanChain[] chains
    }
    class ScanChain {
        string name
        ScanPin scanIn
        ScanPin scanOut
        Optional~string~ commonInPin
        Optional~string~ commonOutPin
    }
    class ScanPartition {
        Optional~string~ name
        uint32 maxBits = 0
    }
    class ScanList {
        ScanInst[] members
        isFloating() bool
        isOrdered() bool
    }
    class ScanInst {
        dbInst inst
        ScanPin scanIn
        ScanPin scanOut
        uint32 bits = 1
    }
    class ScanPin {
        dbBTerm or dbITerm
    }
    ScanManager "1" --> "0..*" ScanChain : chains
    ScanChain "1" --> "1" ScanPartition : partition
    ScanPartition "1" --> "0..*" ScanList : groups
    ScanList "1" --> "1..*" ScanInst : members in order
    ScanChain --> ScanPin : endpoints
    ScanInst --> ScanPin : cell pins
```

### ScanManager

Each design block has one `ScanManager`. Its `chains` collection contains
all scan chains in the block. In the example above, it contains `chain_0`
and `chain_1`.

### ScanChain

A `ScanChain` describes one named path from a scan input to a scan
output. Each chain has its own endpoints and optional default cell pin names.

| Field | Meaning | Example for `chain_0` |
| --- | --- | --- |
| `name` | Chain name | `chain_0` |
| `scanIn` | `START` endpoint | Port `scan_in_1_top` |
| `scanOut` | `STOP` endpoint | Port `outputs_32_top[31]` |
| `commonInPin`, `commonOutPin` | Default `IN` and `OUT` names from `COMMONSCANPINS` | Unspecified |

For example, `COMMONSCANPINS ( IN SI ) ( OUT Q )` supplies the names
`SI` and `Q` for cells in this chain. A cell that specifies only
`( OUT SO )` uses its own `SI` and `SO` pins.

Both `START` and `STOP` are required. When an endpoint names an instance
but omits its pin, `START` uses the common output pin and `STOP` uses the
common input pin. With the defaults above, `START U1` resolves to `U1/Q`
and `STOP U2` resolves to `U2/SI`.

### ScanPartition

Each chain has one `ScanPartition` containing zero or more scan lists.
Chains with the same `PARTITION` name may exchange groups of cells while
preserving the number of chains in the partition. In the example, `clk1`
and `clk2` identify different groups. A chain without a partition name
can only reorder its own cells.

`maxBits` limits the length of this chain in bits. The default value of
zero lets the tool determine the limit. An explicit `MAXBITS` limit must
be at least the current chain length. For example, two chains in `clk1`
can have different limits of 64 and 80 bits.

### ScanList

A `ScanList` is a nonempty group of cells that move as a unit. The number
of members determines the group type.

- `isFloating()` returns true for one member. A chain can have at most one
  `FLOATING` clause with one or more cells. Each cell gets its own list so
  it can move independently.
- `isOrdered()` returns true for two or more members. Each `ORDERED` clause
  forms a separate list of at least two cells in scan-in to scan-out order.

A partition with lists `[A]`, `[B, C]`, and `[D]` can be rearranged to
`[D]`, `[A]`, and `[B, C]`. The pair stays together in the same order.

### ScanInst

A `ScanInst` describes one scan path through an existing design instance
(`dbInst`). A macro with two independent input and output pairs can appear
twice, with a separate `ScanInst` for each pair.

| Field | Meaning |
| --- | --- |
| `inst` | Design instance, such as `my_bank1` |
| `scanIn`, `scanOut` | Resolved pins on the instance. Each direction requires either an explicit pin or a corresponding chain default. An explicit pin takes precedence. |
| `bits` | Shift length of this path. Omitting `BITS` gives a length of 1, as for `my_bank1`. A nonsequential element can specify `BITS 0`. |

### ScanPin

A `ScanPin` refers to one terminal in the design. It can identify either
a top-level port (`dbBTerm`) or a pin on a specific instance (`dbITerm`).

In `chain_0`, the chain input and the cell input are two different pins.
The complete path shows where each one sits.

```text
scan_in_1_top  →  my_bank1/scan_in_1  →  my_bank1/outputs_32[31]  →  outputs_32_top[31]
chain input       cell input             cell output                 chain output
```

## Terms

- **scanDEF**: a DEF file with a SCANCHAINS section
- **scan chain**: the flops form a long shift register
- **scan cell**: scan ff with 2 extra control pins (SE & SI)
- **scan pin**: either a top-level port or a pin on a component
- **scan partition**: a group assigned to chains, which allowed to swap flops with one another
- **scan reorder**: reconnecting the order of flip-flops in scan chains after placement so that each flop feeds a nearby flop. It reduces scan wirelength and congestion without changing the logic under test

## Refs

- [LEF/DEF 5.8 Language Reference, Chapter 4, DEF Syntax — Scan Chains](https://coriolis.lip6.fr/doc/lefdef/lefdefref/DEFSyntax.html)
- [scan-chain-reordering-in-vlsi](https://www.ivlsi.com/scan-chain-reordering-in-vlsi/)
