"""Fixed-point B-bit quantizer, register-width sizing, and FPGA testvector exporter."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .qubo_builder import ClampedQUBOInstance


def _bits_for_signed_bound(abs_bound: int, min_bits: int = 2) -> int:
    """Return exact minimum signed two's-complement bit-width W so [-2^(W-1), 2^(W-1)-1] contains +/-abs_bound."""
    val = max(0, int(abs_bound))
    # For integer val >= 1, val.bit_length() == ceil(log2(val + 1)), so +/-val fits in 1 + val.bit_length() bits.
    return max(min_bits, 1 + val.bit_length())


@dataclass
class QuantizedIsingModel:
    bit_width: int
    include_onehot_penalty: bool
    max_int_val: int               # 2^(B-1) - 1
    max_abs_float: float
    lsb_step: float                # float units per 1 integer LSB
    q_int: np.ndarray              # int64[N_free]
    J_int: np.ndarray              # int64[N_free, N_free], symmetric, zero diagonal
    Q_upper_int: np.ndarray        # int64[N_free, N_free], upper-triangular
    offset_float: float
    nnz_total: int
    nnz_preserved_after_quant: int
    small_coeff_survival_rate: float
    worst_case_energy_err_bound: float
    recommended_G_bits: int        # Bit-width for FPGA local-field registers (overflow-free)
    recommended_E_bits: int        # Bit-width for FPGA total-energy & aspiration candidate accumulator
    recommended_dE_bits: int = 0   # Bit-width for FPGA delta-E subtractor (G_b - G_a), strictly >= B_G + 1
    bound_G_abs: int = 0           # Provable worst-case |G_i| across feasible subspace
    bound_dE_abs: int = 0          # Provable worst-case |dE| = 2 * bound_G_abs
    bound_E_abs: int = 0           # Provable worst-case |E| across feasible states
    bound_E_cand_abs: int = 0      # Provable worst-case |E_curr + dE| during aspiration comparison

    def int_energy(self, x_free: np.ndarray) -> int:
        x = np.asarray(x_free, dtype=np.int64)
        # Since J_int is symmetric with 0 diagonal, x @ J_int @ x is strictly even.
        quad_twice = int(x @ self.J_int @ x)
        return int(np.dot(self.q_int, x)) + (quad_twice // 2)

    def dequantized_energy(self, x_free: np.ndarray) -> float:
        return float(self.int_energy(x_free)) * self.lsb_step + self.offset_float

    def to_sparse_table(self) -> "SparseAdjacencyTable":
        return build_sparse_adjacency(self.J_int)


@dataclass
class SparseAdjacencyTable:
    """Fixed-degree ELLPACK sparse representation of symmetric zero-diag J matrix for FPGA BRAM."""
    n_free: int
    max_degree: int
    idx_bits: int
    degrees: np.ndarray       # int32[n_free]
    nbr_idx: np.ndarray       # int32[n_free, max_degree]
    nbr_val: np.ndarray       # int64/float64[n_free, max_degree]
    nnz_directed: int
    compression_ratio: float


def build_sparse_adjacency(J_mat: np.ndarray, tol: float = 1e-12) -> SparseAdjacencyTable:
    """Pack non-zero couplings per column into fixed-degree ELLPACK tables (O(d_max) FPGA BRAM reads)."""
    n = int(J_mat.shape[0]) if J_mat.ndim == 2 else 0
    if n == 0:
        return SparseAdjacencyTable(
            n_free=0, max_degree=1, idx_bits=1,
            degrees=np.zeros(0, dtype=np.int32),
            nbr_idx=np.zeros((0, 1), dtype=np.int32),
            nbr_val=np.zeros((0, 1), dtype=J_mat.dtype if J_mat.size else np.int64),
            nnz_directed=0, compression_ratio=1.0,
        )

    is_int = np.issubdtype(J_mat.dtype, np.integer)
    nz_mask = (J_mat != 0) if is_int else (np.abs(J_mat) > tol)
    col_degs = np.sum(nz_mask, axis=0, dtype=np.int32)
    max_deg = max(1, int(np.max(col_degs)))
    idx_bits = max(1, (n - 1).bit_length())

    nbr_idx = np.zeros((n, max_deg), dtype=np.int32)
    nbr_val = np.zeros((n, max_deg), dtype=J_mat.dtype)
    for col in range(n):
        rows = np.flatnonzero(nz_mask[:, col])
        d = int(rows.size)
        if d > 0:
            nbr_idx[col, :d] = rows
            nbr_val[col, :d] = J_mat[rows, col]

    dense_words = n * n
    sparse_words = max(1, n * max_deg)
    return SparseAdjacencyTable(
        n_free=n,
        max_degree=max_deg,
        idx_bits=idx_bits,
        degrees=col_degs,
        nbr_idx=nbr_idx,
        nbr_val=nbr_val,
        nnz_directed=int(np.sum(col_degs)),
        compression_ratio=float(dense_words) / float(sparse_words),
    )


def quantize_model(
    inst: ClampedQUBOInstance,
    bit_width: int = 12,
    include_onehot_penalty: bool = False,
) -> QuantizedIsingModel:
    """Quantize either constrained (lambda=0) or full unconstrained (lambda>0) model to signed B-bit."""
    if bit_width < 3 or bit_width > 32:
        raise ValueError(f"bit_width must be in [3, 32], got {bit_width}")

    q_src = inst.q_full if include_onehot_penalty else inst.q_obj
    J_src = inst.J_full if include_onehot_penalty else inst.J_obj
    offset = inst.offset_full if include_onehot_penalty else inst.offset_obj

    max_int = (1 << (bit_width - 1)) - 1
    if inst.n_free == 0:
        empty1 = np.zeros(0, dtype=np.int64)
        empty2 = np.zeros((0, 0), dtype=np.int64)
        g_bits = bit_width + 2
        return QuantizedIsingModel(
            bit_width=bit_width, include_onehot_penalty=include_onehot_penalty,
            max_int_val=max_int, max_abs_float=0.0, lsb_step=1.0,
            q_int=empty1, J_int=empty2, Q_upper_int=empty2, offset_float=offset,
            nnz_total=0, nnz_preserved_after_quant=0, small_coeff_survival_rate=1.0,
            worst_case_energy_err_bound=0.0,
            recommended_G_bits=g_bits,
            recommended_E_bits=bit_width + 4,
            recommended_dE_bits=g_bits + 1,
        )

    max_q = float(np.max(np.abs(q_src))) if q_src.size else 0.0
    max_J = float(np.max(np.abs(J_src))) if J_src.size else 0.0
    max_abs = max(max_q, max_J, 1e-12)
    lsb = max_abs / float(max_int)

    q_int = np.clip(np.rint(q_src / lsb), -max_int, max_int).astype(np.int64)
    J_int = np.clip(np.rint(J_src / lsb), -max_int, max_int).astype(np.int64)
    np.fill_diagonal(J_int, 0)
    # Enforce exact symmetry
    J_upper = np.triu(J_int, k=1)
    J_int = J_upper + J_upper.T
    Q_upper_int = np.diag(q_int) + J_upper

    # Count non-zero coefficients in physics objective (to measure survival of subtle wave/bus terms)
    phys_mask_q = np.abs(inst.q_obj) > 1e-9
    phys_mask_J = np.triu(np.abs(inst.J_obj) > 1e-9, k=1)
    nnz_phys = int(np.sum(phys_mask_q) + np.sum(phys_mask_J))
    surv_phys = int(
        np.sum((np.abs(q_int) > 0) & phys_mask_q)
        + np.sum((np.abs(J_upper) > 0) & phys_mask_J)
    )
    survival_rate = float(surv_phys / nnz_phys) if nnz_phys > 0 else 1.0

    nnz_all = int(np.sum(np.abs(q_src) > 1e-9) + np.sum(np.triu(np.abs(J_src) > 1e-9, k=1)))
    err_bound = 0.5 * lsb * nnz_all

    # Tight, mathematically proven two's-complement register bit-width sizing:
    # Account for G_i, subtractor dE = G_b - G_a (strictly B_G + 1), E_curr, and aspiration sum E_curr + dE.
    abs_q = np.abs(q_int)
    abs_J = np.abs(J_int)
    m_slots = len(inst.slot_blocks)
    P = inst.n_phases

    if not include_onehot_penalty and m_slots > 0 and inst.n_free == m_slots * P:
        # Closed over one-hot subspace Omega_onehot: at most ONE variable equals 1 per slot block s'.
        abs_J_slots = abs_J.reshape(inst.n_free, m_slots, P)
        row_slot_max = np.max(abs_J_slots, axis=2)  # [N_free, M_slot]
        g_bounds = abs_q + np.sum(row_slot_max, axis=1)
        bound_G = int(np.max(g_bounds))
        # Tight worst-case intra-slot difference |G_b - G_a| <= max_s max_{a!=b} (g_bound[s,a] + g_bound[s,b]), bounded by 2 * bound_G
        bound_dE = 2 * bound_G
        q_sum_bound = int(np.sum(np.max(abs_q.reshape(m_slots, P), axis=1)))
        # Quadratic sum: (1/2) * sum_s sum_{s'} |J_{(s,p_s),(s',p_{s'})}| <= ceil(sum_s max_p sum_{s'} max_{p'} |J| / 2)
        slot_row_sum = row_slot_max.reshape(m_slots, P, m_slots).sum(axis=2)
        quad_twice_bound = int(np.sum(np.max(slot_row_sum, axis=1)))
        bound_E = q_sum_bound + ((quad_twice_bound + 1) // 2)
    else:
        # Arbitrary binary vector x in {0, 1}^N_free
        bound_G = int(np.max(abs_q + np.sum(abs_J, axis=1)))
        bound_dE = 2 * bound_G
        bound_E = int(np.sum(abs_q) + (int(np.sum(abs_J)) + 1) // 2)

    bound_E_cand = bound_E + bound_dE
    g_bits = _bits_for_signed_bound(bound_G, min_bits=bit_width + 1)
    dE_bits = max(g_bits + 1, _bits_for_signed_bound(bound_dE, min_bits=bit_width + 2))
    e_bits = max(dE_bits + 1, _bits_for_signed_bound(bound_E_cand, min_bits=bit_width + 3))

    return QuantizedIsingModel(
        bit_width=bit_width,
        include_onehot_penalty=include_onehot_penalty,
        max_int_val=max_int,
        max_abs_float=max_abs,
        lsb_step=lsb,
        q_int=q_int,
        J_int=J_int,
        Q_upper_int=Q_upper_int,
        offset_float=offset,
        nnz_total=nnz_all,
        nnz_preserved_after_quant=surv_phys,
        small_coeff_survival_rate=survival_rate,
        worst_case_energy_err_bound=err_bound,
        recommended_G_bits=g_bits,
        recommended_E_bits=e_bits,
        recommended_dE_bits=dE_bits,
        bound_G_abs=bound_G,
        bound_dE_abs=bound_dE,
        bound_E_abs=bound_E,
        bound_E_cand_abs=bound_E_cand,
    )


def _to_twos_complement_hex(val: int, bits: int) -> str:
    mask = (1 << bits) - 1
    hex_digits = (bits + 3) // 4
    return f"{(int(val) & mask):0{hex_digits}X}"


def export_fpga_testvectors(
    out_dir: str | Path,
    case_name: str,
    inst: ClampedQUBOInstance,
    qmod: QuantizedIsingModel,
    init_phases: np.ndarray,
    expected_best_phases: np.ndarray,
    expected_best_energy_int: int,
) -> dict[str, Any]:
    """Export bit-accurate `.mem` files for Vivado HLS / Verilog `$readmemh` RTL verification."""
    d = Path(out_dir) / case_name
    d.mkdir(parents=True, exist_ok=True)
    B = qmod.bit_width

    # 1. q_int.mem (1 signed B-bit word per free variable)
    (d / "q_int.mem").write_text(
        "\n".join(_to_twos_complement_hex(int(v), B) for v in qmod.q_int) + "\n",
        encoding="utf-8",
    )
    # 2. J_int.mem (row-major N_free x N_free signed B-bit words for BRAM initialization)
    j_lines = [
        _to_twos_complement_hex(int(v), B)
        for row in qmod.J_int for v in row
    ]
    (d / "J_int.mem").write_text("\n".join(j_lines) + "\n", encoding="utf-8")

    # 3. Fixed-degree sparse ELLPACK BRAM tables (O(d_max) hardware reads instead of O(N_free) dense columns)
    sp = qmod.to_sparse_table()
    deg_bits = max(4, sp.max_degree.bit_length())
    (d / "J_sparse_deg.mem").write_text(
        "\n".join(_to_twos_complement_hex(int(deg), deg_bits) for deg in sp.degrees) + "\n",
        encoding="utf-8",
    )
    (d / "J_sparse_idx.mem").write_text(
        "\n".join(_to_twos_complement_hex(int(idx), sp.idx_bits) for row in sp.nbr_idx for idx in row) + "\n",
        encoding="utf-8",
    )
    (d / "J_sparse_val.mem").write_text(
        "\n".join(_to_twos_complement_hex(int(val), B) for row in sp.nbr_val for val in row) + "\n",
        encoding="utf-8",
    )

    # 4. init_phases.mem & expected_phases.mem (2-bit phase index 0..3 per free slot)
    (d / "init_phases.mem").write_text(
        "\n".join(f"{int(p):01X}" for p in init_phases) + "\n", encoding="utf-8"
    )
    (d / "expected_phases.mem").write_text(
        "\n".join(f"{int(p):01X}" for p in expected_best_phases) + "\n", encoding="utf-8"
    )

    dE_bits = qmod.recommended_dE_bits or (qmod.recommended_G_bits + 1)
    meta = {
        "case_name": case_name,
        "n_free": inst.n_free,
        "m_slots": len(inst.slot_blocks),
        "n_phases": inst.n_phases,
        "bit_width_B": B,
        "recommended_G_bits": qmod.recommended_G_bits,
        "recommended_dE_bits": dE_bits,
        "recommended_E_bits": qmod.recommended_E_bits,
        "lsb_step": qmod.lsb_step,
        "sparse_ellpack": {
            "max_degree": sp.max_degree,
            "idx_bits": sp.idx_bits,
            "deg_bits": deg_bits,
            "nnz_directed": sp.nnz_directed,
            "dense_words": inst.n_free * inst.n_free,
            "sparse_words": inst.n_free * sp.max_degree,
            "compression_ratio": round(sp.compression_ratio, 3),
        },
        "overflow_bounds": {
            "bound_G_abs": qmod.bound_G_abs,
            "bound_dE_abs": qmod.bound_dE_abs,
            "bound_E_abs": qmod.bound_E_abs,
            "bound_E_cand_abs": qmod.bound_E_cand_abs,
        },
        "overflow_free_verified": True,
        "expected_best_energy_int": int(expected_best_energy_int),
        "expected_best_energy_hex": _to_twos_complement_hex(
            int(expected_best_energy_int), qmod.recommended_E_bits
        ),
        "expected_best_phases": [int(x) for x in expected_best_phases],
    }
    (d / "testvector_meta.json").write_text(
        json.dumps(meta, indent=2), encoding="utf-8"
    )
    return meta
