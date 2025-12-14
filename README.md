# Branch Predictor Implementation

A high-performance branch predictor implementation featuring TAGE (Tagged Geometric History Length) architecture with multiple prediction components. This project was developed for UCLA M116C/CS51B computer architecture class and achieves competitive prediction accuracy on benchmark traces.

## Overview

This branch predictor combines multiple prediction techniques to minimize mispredictions:

- **TAGE Predictor**: 8 tagged tables with geometric history lengths (6, 11, 17, 26, 37, 49, 57, 63 bits)
- **Bimodal Predictor**: 16K-entry base predictor with 2-bit saturating counters
- **Return Address Stack (RAS)**: 32-entry circular buffer for return instruction prediction
- **Indirect Branch Target Buffer (IBTB)**: 1K-entry direct-mapped table for indirect branches
- **Loop Predictor**: 512-entry table for detecting and predicting tight loops

## Architecture

### TAGE Tables
- **8 tables** with increasing history lengths and tag widths
- **2K entries per table** (11-bit index)
- Geometric progression: 6, 11, 17, 26, 37, 49, 57, 63 bits of history
- Tag widths: 10-14 bits depending on table depth
- Usefulness counters for entry management and allocation

### Prediction Components

1. **Bimodal Predictor**: Provides baseline predictions using PC-indexed 2-bit counters
2. **TAGE Predictor**: Uses global history register (GHR) and path history to index tagged tables
3. **RAS**: Predicts return addresses by maintaining a call/return stack
4. **IBTB**: Caches target addresses for indirect branches
5. **Loop Predictor**: Detects loop iteration patterns for improved accuracy on tight loops

### Key Features

- **Alternate Prediction**: Uses alternate table predictions when provider confidence is low
- **Dynamic Allocation**: Allocates entries in longer-history tables on mispredictions
- **Usefulness Tracking**: Maintains usefulness counters to manage table entries efficiently
- **Path History**: Incorporates path history (18 bits) to reduce aliasing

## Building

### Prerequisites

- C++ compiler with C++11 support (GCC or Clang)
- Make

### Compilation

```bash
cd cbp2-infrastructure-v2/src
make
```

This will produce the `predict` executable in the `src` directory.

## Usage

Run the predictor on a trace file:

```bash
./predict <trace_file>.gz
```

The program will output the **MPKI** (Mispredictions Per Kilo-Instruction) metric for the trace.

### Example

```bash
cd cbp2-infrastructure-v2/src
./predict ../traces/164.gzip/gzip.trace.bz2
```

Output format:
```
X.XXX MPKI
```

## Project Structure

```
cbp2-infrastructure-v2/
├── src/
│   ├── my_predictor.h      # Main predictor implementation
│   ├── predict.cc           # Main simulation driver
│   ├── predictor.h          # Predictor interface
│   ├── branch.h             # Branch instruction definitions
│   ├── trace.h/trace.cc     # Trace file I/O
│   └── Makefile             # Build configuration
├── traces/                  # SPEC2000 benchmark traces
└── doc/                     # Documentation
```

## Implementation Details

### Global History Register (GHR)
- 63-bit history register tracking branch outcomes
- Updated on every conditional branch

### Path History
- 18-bit compressed path history
- Incorporates recent PC values to reduce aliasing

### Allocation Strategy
- Allocates entries in longer-history tables on mispredictions
- Uses random selection to distribute allocations
- Limits allocation to 3 entries per branch to control write traffic
- Resets usefulness counters periodically to prevent stagnation

### Loop Predictor
- Tracks iteration counts for detected loops
- Uses confidence counters to determine when to trust loop predictions
- Overrides TAGE predictions for high-confidence loop patterns

## Performance

The predictor is evaluated on SPEC2000 benchmark traces. Performance is measured in **MPKI** (Mispredictions Per Kilo-Instruction), where lower values indicate better prediction accuracy.

## License

This project is part of a computer architecture course assignment. The infrastructure code is provided by the course instructors.

## References

- TAGE predictor: Seznec, A. (2005). "A 64 Kbytes ISL-TAGE branch predictor"
- Branch prediction competition infrastructure: CBP-2 (Championship Branch Prediction)

