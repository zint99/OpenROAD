# Minimal scan data model API

This draft covers construction, traversal, and attribute access for the
[six Phase 1 classes](dft_data_model_spec.md). Supply attributes when
creating a chain or list. The block owns the scan data, and clients borrow
the returned objects. Collection getters preserve insertion order.

## ScanPin

```cpp
class ScanPin {
 public:
  explicit ScanPin(dbBTerm& port);
  explicit ScanPin(dbITerm& pin);
  dbBTerm* getPort() const;
  dbITerm* getITerm() const;
};
```

Exactly one getter returns a non-null pointer. A chain endpoint can use
either terminal type. A cell access pin always refers to an instance terminal.

## ScanManager

```cpp
class ScanManager {
 public:
  struct ChainSpec {
    std::string name;
    ScanPin input;
    ScanPin output;
    std::optional<std::string> commonInPin = std::nullopt;
    std::optional<std::string> commonOutPin = std::nullopt;
    std::optional<std::string> partitionName = std::nullopt;
    std::uint32_t maxBits = 0;
  };

  static ScanManager& get(dbBlock& block);
  ScanChain& createChain(const ChainSpec& spec);
  std::vector<const ScanChain*> getChains() const;
};
```

`createChain` creates the chain and its single partition together.
`ChainSpec` is an input value. Both endpoints must be resolved terminals
in the block. A positive `maxBits` requires a partition name.

## ScanChain

```cpp
class ScanChain {
 public:
  const std::string& getName() const;
  ScanPin getScanIn() const;
  ScanPin getScanOut() const;
  std::optional<std::string> getCommonInPin() const;
  std::optional<std::string> getCommonOutPin() const;
  ScanPartition& getPartition();
  const ScanPartition& getPartition() const;
};
```

Use the partition returned by a newly created chain to add lists.
Traversing the manager exposes a read-only view of each chain and partition.

## ScanPartition

```cpp
class ScanPartition {
 public:
  struct Member {
    dbInst& inst;
    std::optional<std::string> inPin = std::nullopt;
    std::optional<std::string> outPin = std::nullopt;
    std::uint32_t bits = 1;
  };

  std::optional<std::string> getName() const;
  std::uint32_t getMaxBits() const;
  const ScanList& createList(const std::vector<Member>& members);
  std::vector<const ScanList*> getLists() const;
};
```

`createList` creates the group and its occurrences in the supplied order.
For each `Member`, resolve each omitted pin name using the corresponding
chain default. Both pins must belong to the given instance. Reject an empty
group, unresolved pins, or a group that would exceed a positive bit limit
before adding any members.

## ScanList

```cpp
class ScanList {
 public:
  std::vector<const ScanInst*> getMembers() const;
};
```

One member represents a floating cell. Two or more members form an ordered
group in scan-in to scan-out order.

## ScanInst

```cpp
class ScanInst {
 public:
  dbInst& getInst() const;
  ScanPin getScanIn() const;
  ScanPin getScanOut() const;
  std::uint32_t getBits() const;
};
```

Each occurrence exposes its resolved access pins and bit length, including
an explicit zero for a pass-through cell.

## Example

In a block with no existing chains, create one floating flip-flop and
one ordered buffer and macro pair. The flip-flop uses the chain's default
pins and contributes one bit.

```cpp
void example(dbBlock& block,
             dbBTerm& input,
             dbBTerm& output,
             dbInst& flop,
             dbInst& buffer,
             dbInst& bank)
{
  auto& manager = ScanManager::get(block);
  auto& chain = manager.createChain({.name = "C0",
                                     .input = ScanPin(input),
                                     .output = ScanPin(output),
                                     .commonInPin = "SI",
                                     .commonOutPin = "Q",
                                     .partitionName = "clk1",
                                     .maxBits = 8});
  auto& partition = chain.getPartition();
  partition.createList({{flop}});
  partition.createList({{buffer, "A", "Y", 0}, {bank, "SI0", "SO0", 4}});

  std::uint64_t bits = 0;
  for (const auto* scan_chain : manager.getChains()) {
    for (const auto* list : scan_chain->getPartition().getLists()) {
      for (const auto* member : list->getMembers()) {
        bits += member->getBits();
      }
    }
  }
  assert(bits == 5);
}
```
