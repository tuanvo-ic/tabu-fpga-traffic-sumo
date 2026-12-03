"""Hardware-ready Fixed-Point Swap-Move Warm-Start Tabu Core (Zero TraCI dependencies)."""
from .qubo_builder import PHASE_GROUPS_4, ClampedQUBOInstance, build_traffic_qubo
from .quantizer import (
    QuantizedIsingModel,
    SparseAdjacencyTable,
    build_sparse_adjacency,
    export_fpga_testvectors,
    quantize_model,
)
from .tabu_fixed_point import (
    TabuSolveResult,
    shift_warm_start,
    solve_fp_swap_tabu,
    solve_tabu_bitflip,
)
from .hardware_fsm_model import (
    PHASE_SIGNAL_MASK_2,
    PHASE_SIGNAL_MASK_4,
    HardwareSafetyFSM,
    combinational_conflict_lut,
)
from .controller import RecedingHorizonTabuController, validate_node_observations

__all__ = [
    "PHASE_GROUPS_4",
    "ClampedQUBOInstance",
    "build_traffic_qubo",
    "QuantizedIsingModel",
    "SparseAdjacencyTable",
    "build_sparse_adjacency",
    "quantize_model",
    "export_fpga_testvectors",
    "TabuSolveResult",
    "shift_warm_start",
    "solve_fp_swap_tabu",
    "solve_tabu_bitflip",
    "PHASE_SIGNAL_MASK_2",
    "PHASE_SIGNAL_MASK_4",
    "HardwareSafetyFSM",
    "combinational_conflict_lut",
    "RecedingHorizonTabuController",
    "validate_node_observations",
]
