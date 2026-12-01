/*
 *  ██████╗ ██████╗ ██╗███╗   ██╗
 * ██╔═══██╗██╔══██╗██║████╗  ██║
 * ██║   ██║██║  ██║██║██╔██╗ ██║
 * ██║   ██║██║  ██║██║██║╚██╗██║
 * ╚██████╔╝██████╔╝██║██║ ╚████║
 *  ╚═════╝ ╚═════╝ ╚═╝╚═╝  ╚═══╝
 *
 * Copyright (C) 2026 Réda Chérif-Touil
 * Copyright (C) 2026 Daniel Martin
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/* The MP's blocks in AArch64 code, as c82_mp_host.cpp writes them for
 * x86-64: the same steps, exits and links */

#include "odin/machine/cpu/tms320c82/c82_mp_host.hpp"

#include <algorithm>
#include <array>
#include <bit>

#include "odin/machine/cpu/tms320c82/c82_mp.hpp"
#include "odin/machine/cpu/tms320c82/tms320c82.hpp"

#if defined(ODIN_HOST_AARCH64)

#include "odin/machine/core/arm64_encode.hpp"

namespace odin {

using namespace arm64;

namespace {

bool
is_branch(C82Insn::Op op)
{
	return op == C82Insn::BSR || op == C82Insn::JSR || op == C82Insn::BBZ || op == C82Insn::BBO || op == C82Insn::BCND;
}

constexpr uint32_t
sub64(uint8_t rd, uint8_t rn, uint8_t rm)
{
	return SUB | WIDE | (uint32_t{ rm } << 16) | (uint32_t{ rn } << 5) | rd;
}

constexpr uint32_t
cmp32(uint8_t rn, uint8_t rm)
{
	return SUBS | (uint32_t{ rm } << 16) | (uint32_t{ rn } << 5) | 31;
}

} /* namespace */

void
C82Mp::write_branch(C82MpCode &c, const BlockStep &st)
{
	using C = C82MpCode;
	const auto reg = [this](unsigned n) { return HostCode::place_in(this, &m_r[n & 31]); };
	const C82MpOp &op = st.op;
	const C82Insn &in = st.in;
	const bool from_reg = in.form == C82Insn::REGISTER;

	if (in.op == C82Insn::JSR) {
		if (from_reg)
			c.load(C::X9, C::MP, reg(op.src1), 4);
		else
			c.move(C::X9, op.imm);
		c.load(C::X10, C::MP, reg(op.src2), 4);
		c.emit(ADD | (C::X10 << 16) | (C::X9 << 5) | C::X9);
		c.and_value(C::X9, C::X9, ~3u, C::X10);
	} else if (from_reg) {
		c.load(C::X9, C::MP, reg(op.src1), 4);
		c.emit(lsl(2) | (C::X9 << 5) | C::X9);
		c.add_value(C::X9, C::X9, st.ip, false);
	} else {
		c.move(C::X9, st.ip + 4 * op.imm);
	}
	if (in.op == C82Insn::BSR || in.op == C82Insn::JSR) {
		c.copy(C::NEXT, C::X9);
		if (op.dest) {
			c.move(C::X10, st.ip + st.length + (in.annul ? 0 : 4));
			c.store(C::X10, C::MP, reg(op.dest), 4);
		}
		return;
	}
	c.move(C::NEXT, st.ip + st.length + (in.annul ? 0 : 4));

	C82MpCode::Cond cond = C::EQ;

	if (in.op == C82Insn::BCND) {
		/* The mask of the cases negative (bit 0), zero (1), positive (2) */
		switch (op.a) {
		case 0:
			return;
		case 7:
			c.copy(C::NEXT, C::X9);
			return;
		case 4:
			cond = C::GT;
			break;
		case 2:
			cond = C::EQ;
			break;
		case 6:
			cond = C::GE;
			break;
		case 1:
			cond = C::LT;
			break;
		case 5:
			cond = C::NE;
			break;
		default:
			cond = C::LE;
			break;
		}
		c.load(C::X0, C::MP, reg(op.src2), 4);
		if (op.b == 24)
			c.emit(SBFM | (7 << 10) | (C::X0 << 5) | C::X0);
		else if (op.b == 16)
			c.emit(SBFM | (15 << 10) | (C::X0 << 5) | C::X0);
		c.emit(cmp32(C::X0, C::ZR));
	} else {
		c.load(C::X0, C::MP, reg(op.src2), 4);
		c.emit(ubfx(op.a & 31, 1) | (C::X0 << 5) | C::X0);
		c.emit(cmp32(C::X0, C::ZR));
		cond = in.op == C82Insn::BBO ? C::NE : C::EQ;
	}
	c.emit(CSEL | (C::NEXT << 16) | (static_cast<uint32_t>(cond) << 12) | (C::X9 << 5) | C::NEXT);
}

bool
C82Mp::write_body(C82MpCode &c, const std::vector<BlockStep> &steps, unsigned k, std::vector<C82MpSlow> &slow)
{
	using C = C82MpCode;
	const BlockStep &st = steps[k];
	const C82MpOp &op = st.op;
	const C82Insn &in = st.in;
	const auto at = [this](const void *member) { return HostCode::place_in(this, member); };
	const auto reg = [&](unsigned n) { return at(&m_r[n & 31]); };
	const bool from_reg = in.form == C82Insn::REGISTER;
	const auto source1 = [&](uint8_t to) {
		if (from_reg)
			c.load(to, C::MP, reg(op.src1), 4);
		else
			c.move(to, op.imm);
	};
	const auto put = [&](uint8_t from, unsigned dest) {
		if (dest & 31)
			c.store(from, C::MP, reg(dest), 4);
	};
	const auto rrr = [&](uint32_t code, uint8_t rd, uint8_t rn, uint8_t rm) {
		c.emit(code | (uint32_t{ rm } << 16) | (uint32_t{ rn } << 5) | rd);
	};

	switch (in.op) {
	case C82Insn::ADD:
	case C82Insn::SUB: {
		const bool sub = in.op == C82Insn::SUB;

		if (in.is_unsigned && !op.dest)
			return true;
		source1(C::X0);
		c.load(C::X1, C::MP, reg(op.src2), 4);
		rrr(sub ? SUBS : ADDS, C::X0, C::X0, C::X1);
		if (!in.is_unsigned) {
			C82MpSlow s;

			s.kind = C82MpSlow::SIGNED_OVERFLOW;
			s.k = k;
			s.dest = op.dest;
			s.from.push_back(c.far_jump_if(C::VS));
			slow.push_back(std::move(s));
		}
		put(C::X0, op.dest);
		return true;
	}
	case C82Insn::LOGIC: {
		/* The truth table: bit 0 a&b, 1 a&~b, 2 ~a&b, 3 ~a&~b */
		static constexpr uint32_t BIC = 0x0A200000, EON = 0x4A200000;

		if (!op.dest)
			return true;
		source1(C::X0);
		c.load(C::X1, C::MP, reg(op.src2), 4);
		switch (in.logic) {
		case 0:
			c.move(C::X0, 0);
			break;
		case 1:
			rrr(AND, C::X0, C::X0, C::X1);
			break;
		case 2:
			rrr(BIC, C::X0, C::X0, C::X1);
			break;
		case 3:
			break;
		case 4:
			rrr(BIC, C::X0, C::X1, C::X0);
			break;
		case 5:
			c.copy(C::X0, C::X1);
			break;
		case 6:
			rrr(EOR, C::X0, C::X0, C::X1);
			break;
		case 7:
			rrr(ORR, C::X0, C::X0, C::X1);
			break;
		case 8:
			rrr(ORR, C::X0, C::X0, C::X1);
			rrr(ORN, C::X0, C::ZR, C::X0);
			break;
		case 9:
			rrr(EON, C::X0, C::X0, C::X1);
			break;
		case 10:
			rrr(ORN, C::X0, C::ZR, C::X1);
			break;
		case 11:
			rrr(ORN, C::X0, C::X0, C::X1);
			break;
		case 12:
			rrr(ORN, C::X0, C::ZR, C::X0);
			break;
		case 13:
			rrr(ORN, C::X0, C::X1, C::X0);
			break;
		case 14:
			rrr(AND, C::X0, C::X0, C::X1);
			rrr(ORN, C::X0, C::ZR, C::X0);
			break;
		default:
			c.move(C::X0, ~0u);
			break;
		}
		put(C::X0, op.dest);
		return true;
	}
	case C82Insn::SHIFT: {
		if (in.form != C82Insn::SHORT)
			return false;

		static constexpr uint8_t MERGE[8] = { 0, 1, 2, 0, 1, 2, 0, 1 };
		const uint32_t cm = op.aux;
		unsigned kind = MERGE[in.merge];

		if (kind == 2) {
			if ((cm & (cm + 1)) != 0)
				return false;
			if (!cm || cm == ~0u)
				kind = 0;
		}
		if (!op.dest)
			return true;
		c.load(C::X0, C::MP, reg(op.src2), 4);
		if (op.a & 31)
			c.emit(EXTR | (C::X0 << 16) | ((32 - (op.a & 31)) << 10) | (C::X0 << 5) | C::X0);
		if (cm != ~0u)
			c.and_value(C::X0, C::X0, cm, C::X2);
		if (kind == 1 && cm != ~0u) {
			c.load(C::X1, C::MP, reg(op.dest), 4);
			c.and_value(C::X1, C::X1, ~cm, C::X2);
			rrr(ORR, C::X0, C::X0, C::X1);
		} else if (kind == 2) {
			c.emit(lsl(31 - op.b) | (C::X0 << 5) | C::X1);
			c.emit(asr(31) | (C::X1 << 5) | C::X1);
			c.and_value(C::X1, C::X1, ~cm, C::X2);
			rrr(ORR, C::X0, C::X0, C::X1);
		}
		put(C::X0, op.dest);
		return true;
	}
	case C82Insn::SWCR: {
		if (from_reg || in.imm < IN0P || in.imm > OUTP)
			return false;

		const int32_t pointer = in.imm == IN0P ? at(&m_in0p) : in.imm == IN1P ? at(&m_in1p) : at(&m_outp);

		c.load(C::X0, C::MP, pointer, 4);
		c.move(C::X1, 1);
		c.store(C::X1, C::MP, at(&m_park.spoiled), 1);
		c.load(C::X1, C::MP, reg(op.src2), 4);
		c.store(C::X1, C::MP, pointer, 4);
		put(C::X0, op.dest);
		return true;
	}
	case C82Insn::LOAD:
	case C82Insn::STORE:
		if (in.op == C82Insn::LOAD && in.is_unsigned && in.size >= 2)
			return false;
		return write_memory(c, steps, k, slow);
	case C82Insn::CMP:
		if (!op.dest)
			return true;
		source1(C::X0);
		c.load(C::X1, C::MP, reg(op.src2), 4);
		c.call_to(reinterpret_cast<uintptr_t>(&C82Mp::compare_all));
		put(C::X0, op.dest);
		return true;
	case C82Insn::FADD:
	case C82Insn::FSUB:
	case C82Insn::FMPY:
	case C82Insn::FDIV:
	case C82Insn::FCMP:
	case C82Insn::FRND:
	case C82Insn::VECTOR:
		return write_float(c, steps, k, slow);
	default:
		return false;
	}
}

namespace {

/* fcmp's status by (x < y, =, >), (x < 0, = 0, > 0), y < 0 */
const std::array<uint32_t, 18> &
compare_table()
{
	static const std::array<uint32_t, 18> table = [] {
		std::array<uint32_t, 18> t{};
		static constexpr float VALUES[] = { -2.0f, -1.0f, -0.5f, 0.0f, 0.5f, 1.0f, 2.0f };

		for (const float x : VALUES)
			for (const float y : VALUES) {
				uint32_t status = 0;

				c82_fast::compare(std::bit_cast<uint32_t>(x), FP_SINGLE, std::bit_cast<uint32_t>(y), FP_SINGLE, status);
				t[static_cast<size_t>(((x > y) + (x >= y)) * 6 + ((x > 0) + (x >= 0)) * 2 + (y < 0))] = status;
			}
		return t;
	}();

	return table;
}

constexpr uint8_t X8 = 8, FAILED = 15;
constexpr uint32_t REV = 0x5AC00800, REV16 = 0x5AC00400, REV64 = 0xDAC00C00, MUL = 0x1B007C00,
	FMOV_SW = 0x1E270000, FMOV_WS = 0x1E260000, FMOV_DX = 0x9E670000, FMOV_XD = 0x9E660000,
	FMOV_D = 0x1E604000, FCVT_DS = 0x1E22C000, FCVT_SD = 0x1E624000, FMUL_D = 0x1E600800,
	FADD_D = 0x1E602800, FSUB_D = 0x1E603800, FDIV_D = 0x1E601800, FCMP_D = 0x1E602000, FCMP_S = 0x1E202000,
	SCVTF_SW = 0x1E220000, SCVTF_DW = 0x1E620000, SCVTF_DX = 0x9E620000;

/* Rd = Rn op Rm, on 32 bits (64 with WIDE in code) */
void
rrr(C82MpCode &c, uint32_t code, uint8_t rd, uint8_t rn, uint8_t rm)
{
	c.emit(code | (uint32_t{ rm } << 16) | (uint32_t{ rn } << 5) | rd);
}

/* Shifts on 64 bits */
constexpr uint32_t
lsl64(uint32_t count)
{
	return UBFM | WIDE | (1 << 22) | (((64 - count) & 63) << 16) | ((63 - count) << 10);
}

constexpr uint32_t
lsr64(uint32_t count)
{
	return UBFM | WIDE | (1 << 22) | (count << 16) | (63 << 10);
}

/* rd = cond ? 1 : 0 */
void
cset(C82MpCode &c, uint8_t rd, C82MpCode::Cond cond)
{
	c.emit(CSINC | (31 << 16) | (static_cast<uint32_t>(cond ^ 1) << 12) | (31 << 5) | rd);
}

} /* namespace */

/* The routines of c82_mp_host_exec.cpp in AArch64 code: the same cases, the
 * same registers (eax w0, ecx w1, rdx x2, r8-r11 x8-x11, xmm0-5 d0-d5); w15
 * 1 in place of the carry for a case not theirs */
void
C82Mp::write_helpers()
{
	C82MpCode &c = *m_code;
	using C = C82MpCode;
	const Tms320c82::MpMap map = m_chip.mp_map();
	const auto at = [this](const void *member) { return HostCode::place_in(this, member); };
	const int32_t FPST_AT = at(&m_fpst);
	const auto fp = [&](uint32_t code, uint8_t d, uint8_t n, uint8_t m = 0) {
		c.emit(code | (uint32_t{ m } << 16) | (uint32_t{ n } << 5) | d);
	};

	c.writable();
	const uint32_t fail = c.here();
	c.move(FAILED, 1);
	c.emit(RET);
	const auto ok = [&] {
		c.copy(FAILED, C::ZR);
		c.emit(RET);
	};
	const auto cmp = [&](uint8_t rn, uint32_t value) {
		c.move(C::X16, value);
		rrr(c, SUBS, C::ZR, rn, C::X16);
	};

	for (unsigned h = H_LOAD8S; h <= H_STORE64; h++) {
		const bool store = h >= H_STORE8;
		const unsigned size = store ? h - H_STORE8 : h <= H_LOAD8U ? 0 : h <= H_LOAD16U ? 1 : h - H_LOAD32 + 2;

		m_helper[h] = c.here();
		cmp(C::X0, 0x02000000);
		const HostCode::Jump internal = c.jump_if(C::LO);
		HostCode::Jump code{};
		uint32_t checked = 0;

		c.emit(lsr(20) | (C::X0 << 5) | C::X10);
		rrr(c, ADD | WIDE | (4 << 10), C::X16, C::PAGES, C::X10);
		c.load(C::X2, C::X16, 0, 8);
		c.jump_to_if_zero(C::X2, true, fail);
		if (store) {
			c.load(C::X9, C::X16, map.writable, 1);
			c.jump_to_if_zero(C::X9, true, fail);
			c.load(C::X9, C::X16, map.watched, 1);
			c.jump_to_if_zero(C::X9, false, fail);
			c.load(C::X9, C::X16, map.code, 1);
			code = c.jump_if_zero(C::X9, false);
			checked = c.here();
		}
		c.emit(ubfx(0, 20) | (C::X0 << 5) | C::X10);
		rrr(c, ADD | WIDE, C::X2, C::X2, C::X10);
		const HostCode::Jump plain = c.jump_ahead();
		c.bind(internal);
		c.emit(lsr(12) | (C::X0 << 5) | C::X10);
		c.add_value(C::X16, C::PAGES, map.internal);
		c.emit(indexed(LDRSH) | 0x1000 | (C::X10 << 16) | (C::X16 << 5) | C::X10);
		c.emit(SUBS_VALUE | (C::X10 << 5) | C::ZR);
		c.jump_to_if(C::LT, fail);
		if (store) {
			c.load(C::X9, C::MP, at(&m_user), 1);
			c.jump_to_if_zero(C::X9, false, fail);
			c.emit(lsr(12) | (C::X10 << 5) | C::X2);
			c.add_value(C::X16, C::PAGES, map.lines);
			c.emit(indexed(LDR_X) | 0x1000 | (C::X2 << 16) | (C::X16 << 5) | C::X2);
			c.emit(lsr(6) | (C::X0 << 5) | C::X11);
			rrr(c, LSRV | WIDE, C::X2, C::X2, C::X11);
			c.emit(ubfx(0, 1) | WIDE | (1 << 22) | (C::X2 << 5) | C::X2);
			c.jump_to_if_zero(C::X2, false, fail);
		}
		c.emit(ubfx(0, 12) | (C::X0 << 5) | C::X2);
		rrr(c, ADD | WIDE, C::X2, C::X2, C::X10);
		rrr(c, ADD | WIDE, C::X2, C::X2, C::PAGES);
		c.add_value(C::X2, C::X2, map.ram);
		c.bind(plain);
		if (store) {
			write_store(c, size);
			ok();
			c.bind(code);
			c.emit(lsr(20) | (C::X0 << 5) | C::X11);
			c.add_value(C::X16, C::MP, at(m_code_lines.data()));
			c.emit(indexed(LDR_X) | 0x1000 | (C::X11 << 16) | (C::X16 << 5) | C::X11);
			c.emit(ubfx(12, 8) | (C::X0 << 5) | C::X9);
			c.emit(indexed(LDR_X) | 0x1000 | (C::X9 << 16) | (C::X11 << 5) | C::X11);
			c.emit(lsr(6) | (C::X0 << 5) | C::X9);
			rrr(c, LSRV | WIDE, C::X11, C::X11, C::X9);
			c.emit(ubfx(0, 1) | WIDE | (1 << 22) | (C::X11 << 5) | C::X11);
			c.jump_to_if_zero(C::X11, false, fail);
			c.jump_back(checked);
			continue;
		}
		switch (size) {
		case 0:
			c.load(C::X0, C::X2, 0, 1, h == H_LOAD8S);
			break;
		case 1:
			c.load(C::X0, C::X2, 0, 2);
			c.emit(REV16 | (C::X0 << 5) | C::X0);
			if (h == H_LOAD16S)
				c.emit(SBFM | (15 << 10) | (C::X0 << 5) | C::X0);
			break;
		case 2:
			c.load(C::X0, C::X2, 0, 4);
			c.emit(REV | (C::X0 << 5) | C::X0);
			break;
		default:
			c.load(C::X0, C::X2, 0, 8);
			c.emit(REV64 | (C::X0 << 5) | C::X0);
			break;
		}
		ok();
	}

	const auto mode = [&](uint32_t bit) {
		c.load(C::X16, C::MP, at(&m_float_mode), 1);
		c.and_value(C::X16, C::X16, bit, C::X17);
		c.jump_to_if_zero(C::X16, true, fail);
	};
	/* c82_fast::single_in(v): normal or zero */
	const auto single_in = [&](uint8_t v) {
		rrr(c, ADD, C::X11, v, v);
		c.add_value(C::X11, C::X11, 0xFF000000u, false);
		cmp(C::X11, 0xFE000000u);
		const HostCode::Jump in = c.jump_if(C::LO);
		c.and_value(C::X16, v, 0x7FFFFFFFu, C::X17);
		c.jump_to_if_zero(C::X16, false, fail);
		c.bind(in);
	};
	const auto differ = [&](uint8_t into, uint8_t a, uint8_t b) {
		fp(FCMP_D, 0, a, b);
		cset(c, into, C::NE);
	};
	/* The flags of single_out(f) for f's bits in w0: lower when in range */
	const auto single_out = [&] {
		c.and_value(C::X11, C::X0, 0x7F800000u, C::X17);
		c.add_value(C::X11, C::X11, -(int64_t{ 2 } << 23), false);
		cmp(C::X11, 252u << 23);
	};
	const auto single_out_or_zero = [&](uint8_t zd) {
		single_out();
		const HostCode::Jump out = c.jump_if(C::LO);
		fp(FMOV_XD, C::X11, zd);
		c.emit(lsl64(1) | (C::X11 << 5) | C::X11);
		c.jump_to_if_zero(C::X11, false, fail);
		c.bind(out);
	};
	const auto done = [&] {
		c.load(C::X2, C::MP, FPST_AT, 4);
		c.and_value(C::X2, C::X2, 0x07FE0000u, C::X17);
		rrr(c, ORR, C::X2, C::X2, C::X10);
		c.move(C::X16, 0x00400001u);
		rrr(c, MUL, C::X1, C::X1, C::X16);
		rrr(c, ORR, C::X2, C::X2, C::X1);
		c.store(C::X2, C::MP, FPST_AT, 4);
	};
	const auto done_drm = [&] {
		c.load(C::X2, C::MP, FPST_AT, 4);
		c.emit(lsr(10) | (C::X2 << 5) | C::X11);
		c.and_value(C::X11, C::X11, 0x180, C::X17);
		c.and_value(C::X2, C::X2, 0x07FE0000u, C::X17);
		rrr(c, ORR, C::X2, C::X2, C::X11);
		rrr(c, ORR, C::X2, C::X2, C::X10);
		c.store(C::X2, C::MP, FPST_AT, 4);
	};
	const auto widen = [&] {
		fp(FMOV_SW, 0, C::X0);
		fp(FCVT_DS, 0, 0);
		fp(FMOV_SW, 1, C::X1);
		fp(FCVT_DS, 1, 1);
	};

	m_helper[H_FMPY] = c.here();
	mode(2);
	single_in(C::X0);
	single_in(C::X1);
	widen();
	fp(FMUL_D, 0, 0, 1);
	fp(FCVT_SD, 2, 0);
	fp(FMOV_WS, C::X0, 2);
	single_out_or_zero(0);
	fp(FCVT_DS, 3, 2);
	differ(C::X1, 3, 0);
	done();
	ok();

	m_helper[H_FADD] = c.here();
	mode(2);
	single_in(C::X0);
	single_in(C::X1);
	widen();
	fp(FADD_D, 2, 0, 1);
	fp(FCVT_SD, 3, 2);
	fp(FMOV_WS, C::X0, 3);
	single_out_or_zero(2);
	/* sum_error(x, y, s): bb = s - x, (x - (s - bb)) + (y - bb) */
	fp(FSUB_D, 4, 2, 0);
	fp(FSUB_D, 5, 2, 4);
	fp(FSUB_D, 0, 0, 5);
	fp(FSUB_D, 1, 1, 4);
	fp(FADD_D, 0, 0, 1);
	fp(FMOV_DX, 4, C::ZR);
	differ(C::X1, 0, 4);
	fp(FCVT_DS, 5, 3);
	differ(C::X9, 5, 2);
	rrr(c, ORR, C::X1, C::X1, C::X9);
	done();
	ok();

	m_helper[H_FDIV] = c.here();
	mode(2);
	single_in(C::X0);
	single_in(C::X1);
	c.and_value(C::X16, C::X1, 0x7FFFFFFFu, C::X17);
	c.jump_to_if_zero(C::X16, true, fail);
	c.copy(C::X9, C::X0);
	widen();
	fp(FDIV_D, 2, 0, 1);
	fp(FCVT_SD, 3, 2);
	fp(FMOV_WS, C::X0, 3);
	{
		rrr(c, ADDS, C::X9, C::X9, C::X9);
		const HostCode::Jump zero = c.jump_if(C::EQ);
		single_out();
		c.jump_to_if(C::HS, fail);
		c.bind(zero);
	}
	fp(FCVT_DS, 4, 3);
	fp(FMUL_D, 4, 4, 1);
	differ(C::X1, 4, 0);
	done();
	ok();

	m_helper[H_FCMP] = c.here();
	mode(1);
	single_in(C::X0);
	single_in(C::X1);
	fp(FMOV_SW, 0, C::X0);
	fp(FMOV_SW, 1, C::X1);
	fp(FMOV_SW, 2, C::ZR);
	fp(FCMP_S, 0, 0, 1);
	cset(c, X8, C::GT);
	cset(c, C::X16, C::GE);
	rrr(c, ADD, X8, X8, C::X16);
	fp(FCMP_S, 0, 0, 2);
	cset(c, C::X9, C::GT);
	cset(c, C::X16, C::GE);
	rrr(c, ADD, C::X9, C::X9, C::X16);
	fp(FCMP_S, 0, 2, 1);
	cset(c, C::X11, C::GT);
	rrr(c, ADD | (1 << 10), X8, X8, X8);
	rrr(c, ADD, X8, X8, C::X9);
	rrr(c, ADD | (1 << 10), X8, C::X11, X8);
	c.move(C::X1, reinterpret_cast<uintptr_t>(compare_table().data()), true);
	c.emit(indexed(LDR_W) | 0x1000 | (uint32_t{ X8 } << 16) | (C::X1 << 5) | C::X0);
	done_drm();
	ok();

	m_helper[H_VRND_SD] = c.here();
	mode(1);
	single_in(C::X0);
	fp(FMOV_SW, 0, C::X0);
	fp(FCVT_DS, 0, 0);
	fp(FMOV_XD, C::X0, 0);
	done_drm();
	ok();

	for (unsigned h = H_CVT_IS; h <= H_CVT_SD; h++) {
		m_helper[h] = c.here();
		mode(1);
		if (h == H_CVT_IS) {
			c.add_value(C::X11, C::X0, 0x01000000, false);
			cmp(C::X11, 0x02000000);
			c.jump_to_if(C::HI, fail);
		} else if (h == H_CVT_US) {
			cmp(C::X0, 0x01000000);
			c.jump_to_if(C::HI, fail);
		} else if (h == H_CVT_SD) {
			single_in(C::X0);
		}
		switch (h) {
		case H_CVT_IS:
		case H_CVT_US:
			fp(SCVTF_SW, 0, C::X0);
			fp(FMOV_WS, C::X0, 0);
			break;
		case H_CVT_ID:
			fp(SCVTF_DW, 0, C::X0);
			fp(FMOV_XD, C::X0, 0);
			break;
		case H_CVT_UD:
			fp(SCVTF_DX, 0, C::X0);
			fp(FMOV_XD, C::X0, 0);
			break;
		default:
			fp(FMOV_SW, 0, C::X0);
			fp(FCVT_DS, 0, 0);
			fp(FMOV_XD, C::X0, 0);
			break;
		}
		c.copy(C::X1, C::ZR);
		done();
		ok();
	}

	for (const bool single : { true, false }) {
		m_helper[single ? H_VMAC_S : H_VMAC_D] = c.here();
		mode(single ? 1 : 2);
		single_in(C::X0);
		single_in(C::X1);
		{
			/* double_in(x2): 2^-969 up, finite, or zero */
			c.emit(ubfx(52, 11) | WIDE | (1 << 22) | (C::X2 << 5) | C::X9);
			c.add_value(C::X9, C::X9, -54, false);
			cmp(C::X9, 2047 - 54);
			const HostCode::Jump in = c.jump_if(C::LO);
			c.emit(lsl64(1) | (C::X2 << 5) | C::X9);
			c.jump_to_if_zero(C::X9, false, fail);
			c.bind(in);
		}
		widen();
		fp(FMUL_D, 0, 0, 1);
		fp(FMOV_DX, 1, C::X2);
		fp(FADD_D, 2, 1, 0);
		/* sum_error(a, p, s): bb = s - a, (a - (s - bb)) + (p - bb) */
		fp(FSUB_D, 3, 2, 1);
		fp(FSUB_D, 4, 2, 3);
		fp(FSUB_D, 1, 1, 4);
		fp(FSUB_D, 0, 0, 3);
		fp(FADD_D, 1, 1, 0);
		fp(FMOV_XD, C::X0, 2);
		fp(FMOV_XD, C::X2, 1);
		{
			c.emit(ubfx(52, 11) | WIDE | (1 << 22) | (C::X0 << 5) | C::X1);
			c.add_value(C::X1, C::X1, -(single ? 1023 - 125 : 2), false);
			cmp(C::X1, single ? 252 : 2044);
			const HostCode::Jump in = c.jump_if(C::LO);
			c.emit(lsl64(1) | (C::X0 << 5) | C::X1);
			c.jump_to_if_zero(C::X1, false, fail);
			c.bind(in);
		}
		c.emit(lsl64(1) | (C::X2 << 5) | C::X9);
		c.emit(SUBS_VALUE | WIDE | (C::X9 << 5) | C::ZR);
		cset(c, X8, C::NE);
		c.copy(C::X1, X8);
		if (single) {
			/* toward zero: t = s cut to a single, one step lower when t = s
			 * and the exact sum lies below it */
			c.emit(AND_VALUE | WIDE | (1 << 22) | (35 << 16) | (34 << 10) | (C::X0 << 5) | C::X9);
			rrr(c, SUBS | WIDE, C::ZR, C::X9, C::X0);
			cset(c, C::X11, C::NE);
			rrr(c, ORR, C::X1, C::X1, C::X11);
			rrr(c, EOR | WIDE, C::X2, C::X2, C::X0);
			c.emit(lsr64(63) | (C::X2 << 5) | C::X2);
			rrr(c, AND, C::X2, C::X2, X8);
			c.emit(EOR_VALUE | (C::X11 << 5) | C::X11);
			rrr(c, AND, C::X2, C::X2, C::X11);
			rrr(c, SUB | WIDE | (29 << 10), C::X9, C::X9, C::X2);
			fp(FMOV_DX, 0, C::X9);
			fp(FCVT_SD, 0, 0);
			fp(FMOV_WS, C::X0, 0);
		}
		done();
		ok();
	}
	c.ready();
}

/* The store of w1 (x1 for a doubleword) at x2, in the C82's byte order */
void
C82Mp::write_store(C82MpCode &c, unsigned size)
{
	using C = C82MpCode;

	c.move(C::X16, 1);
	c.store(C::X16, C::MP, HostCode::place_in(this, &m_park.spoiled), 1);
	switch (size) {
	case 0:
		c.store(C::X1, C::X2, 0, 1);
		break;
	case 1:
		c.emit(REV16 | (C::X1 << 5) | C::X1);
		c.store(C::X1, C::X2, 0, 2);
		break;
	case 2:
		c.emit(REV | (C::X1 << 5) | C::X1);
		c.store(C::X1, C::X2, 0, 4);
		break;
	default:
		c.emit(REV64 | (C::X1 << 5) | C::X1);
		c.store(C::X1, C::X2, 0, 8);
		break;
	}
}

void
C82Mp::call_helper(C82MpCode &c, unsigned h, std::vector<HostCode::Jump> &slow)
{
	const int64_t words = (static_cast<int64_t>(m_helper[h]) - static_cast<int64_t>(c.here())) / 4;

	c.emit(BL | (static_cast<uint32_t>(words) & 0x03FFFFFF));
	c.emit(CBZ | (2 << 5) | FAILED);
	slow.push_back(c.jump_ahead());
}

bool
C82Mp::write_memory(C82MpCode &c, const std::vector<BlockStep> &steps, unsigned k, std::vector<C82MpSlow> &slow)
{
	using C = C82MpCode;
	const BlockStep &st = steps[k];
	const C82MpOp &op = st.op;
	const C82Insn &in = st.in;
	const auto reg = [&](unsigned n) { return HostCode::place_in(this, &m_r[n & 31]); };
	const unsigned size = in.size;
	const bool store = in.op == C82Insn::STORE;
	C82MpSlow s;

	if (m_chip.mp_map().page != 16)
		return false;
	s.k = k;
	c.load(C::X0, C::MP, reg(op.src2), 4);
	if (in.form == C82Insn::REGISTER) {
		c.load(C::X1, C::MP, reg(op.src1), 4);
		if (in.scale && size)
			c.emit(lsl(size) | (C::X1 << 5) | C::X1);
		rrr(c, ADD, C::X0, C::X0, C::X1);
	} else if (const uint32_t offset = in.scale ? op.imm << size : op.imm) {
		c.add_value(C::X0, C::X0, offset, false);
	}
	if (in.modify)
		c.copy(X8, C::X0);
	if (size)
		c.and_value(C::X0, C::X0, ~((1u << size) - 1), C::X16);
	if (store)
		write_data(c, op.dest, size);

	unsigned helper = H_LOAD32 + size - 2;

	if (store)
		helper = H_STORE8 + size;
	else if (size == 0)
		helper = in.is_unsigned ? H_LOAD8U : H_LOAD8S;
	else if (size == 1)
		helper = in.is_unsigned ? H_LOAD16U : H_LOAD16S;
	call_helper(c, helper, s.from);
	if (in.modify && op.src2)
		c.store(X8, C::MP, reg(op.src2), 4);
	if (!store)
		write_loaded(c, size, op.dest);
	s.back = c.here();
	slow.push_back(std::move(s));
	return true;
}

/* w1 = the data of a store from reg (x1 = its pair for a doubleword: the
 * odd register high) */
void
C82Mp::write_data(C82MpCode &c, unsigned reg_number, unsigned size)
{
	using C = C82MpCode;
	const auto reg = [&](unsigned n) { return HostCode::place_in(this, &m_r[n & 31]); };

	if (size == 3) {
		c.load(C::X1, C::MP, reg(reg_number | 1u), 4);
		c.load(C::X9, C::MP, reg(reg_number & ~1u), 4);
		rrr(c, ORR | WIDE | (32 << 10), C::X1, C::X9, C::X1);
	} else {
		c.load(C::X1, C::MP, reg(reg_number), 4);
	}
}

/* w0 (x0 for a doubleword) into dest: the pair for a doubleword, none into
 * r0 */
void
C82Mp::write_loaded(C82MpCode &c, unsigned size, unsigned dest)
{
	using C = C82MpCode;
	const auto reg = [this](unsigned n) { return HostCode::place_in(this, &m_r[n & 31]); };

	if (size < 3) {
		if (dest)
			c.store(C::X0, C::MP, reg(dest), 4);
	} else if (dest) {
		if (dest & ~1u)
			c.store(C::X0, C::MP, reg(dest & ~1u), 4);
		c.emit(lsr64(32) | (C::X0 << 5) | C::X0);
		c.store(C::X0, C::MP, reg(dest | 1u), 4);
	}
}

bool
C82Mp::write_float(C82MpCode &c, const std::vector<BlockStep> &steps, unsigned k, std::vector<C82MpSlow> &slow)
{
	using C = C82MpCode;
	const BlockStep &st = steps[k];
	const C82MpOp &op = st.op;
	const C82Insn &in = st.in;
	const auto at = [this](const void *member) { return HostCode::place_in(this, member); };
	const auto reg = [&](unsigned n) { return at(&m_r[n & 31]); };
	const bool is_long = in.form == C82Insn::LONG;
	C82MpSlow s;

	s.k = k;
	const auto sources = [&](bool two) {
		if (is_long)
			c.move(C::X0, op.imm);
		else
			c.load(C::X0, C::MP, reg(op.src1), 4);
		if (two)
			c.load(C::X1, C::MP, reg(op.src2), 4);
	};
	const auto fixed = [&](uint32_t round) { c.move(C::X10, op.aux | round << 7); };
	const auto negate = [&](uint8_t r) { c.emit(EOR_VALUE | (1 << 16) | (uint32_t{ r } << 5) | r); };
	const auto pair_out = [&](unsigned dest) {
		if (dest & ~1u) {
			c.store(C::X0, C::MP, reg(dest & ~1u), 4);
			c.emit(lsr64(32) | (C::X0 << 5) | C::X0);
			c.store(C::X0, C::MP, reg(dest | 1u), 4);
		}
	};

	switch (in.op) {
	case C82Insn::FADD:
	case C82Insn::FSUB:
	case C82Insn::FMPY:
	case C82Insn::FDIV: {
		const uint8_t t1 = is_long && in.p1 == FP_DOUBLE ? uint8_t{ FP_SINGLE } : in.p1;

		if (t1 != FP_SINGLE || in.p2 != FP_SINGLE || in.pd != FP_SINGLE)
			return false;
		sources(true);
		if (in.op == C82Insn::FSUB)
			negate(C::X1);
		fixed(0);
		call_helper(c, in.op == C82Insn::FMPY ? H_FMPY : in.op == C82Insn::FDIV ? H_FDIV : H_FADD, s.from);
		if (op.dest)
			c.store(C::X0, C::MP, reg(op.dest), 4);
		break;
	}
	case C82Insn::FRND: {
		const uint8_t t1 = op.a, td = op.b;
		unsigned helper = HELPERS;

		if (td == FP_SINGLE)
			helper = t1 == FP_INT ? H_CVT_IS : t1 == FP_UINT ? H_CVT_US : HELPERS;
		else if (td == FP_DOUBLE)
			helper = t1 == FP_INT ? H_CVT_ID : t1 == FP_UINT ? H_CVT_UD : t1 == FP_SINGLE ? H_CVT_SD : HELPERS;
		if (helper == HELPERS)
			return false;
		sources(false);
		fixed(op.c);
		call_helper(c, helper, s.from);
		if (td == FP_SINGLE) {
			if (op.dest)
				c.store(C::X0, C::MP, reg(op.dest), 4);
		} else {
			pair_out(op.dest);
		}
		break;
	}
	case C82Insn::FCMP:
		if (op.a != FP_SINGLE || op.b != FP_SINGLE)
			return false;
		sources(true);
		fixed(0);
		call_helper(c, H_FCMP, s.from);
		if (op.dest)
			c.store(C::X0, C::MP, reg(op.dest), 4);
		break;
	case C82Insn::VECTOR: {
		unsigned kind = 0;

		if (in.vop == 2 && in.p1 == FP_SINGLE && in.pd == FP_SINGLE)
			kind = 0;
		else if (in.vop == 4 || in.vop == 5)
			kind = 1;
		else if ((in.vop == 6 || in.vop == 7) && in.p1 == FP_SINGLE)
			kind = in.vop == 6 ? 2 : 3;
		else
			return false;

		const bool to_accumulator = op.a & 1, zero = op.a & 4;
		const uint8_t p1 = (op.a >> 3) & 3, td = (op.a >> 5) & 3;
		const bool double_result = kind >= 2 && td == FP_DOUBLE;
		const int32_t ACC = at(&m_acc[op.b & 3]);

		if (kind == 1 && (p1 != FP_SINGLE || td != FP_DOUBLE))
			return false;
		sources(kind != 1);
		if (kind == 0) {
			fixed(0);
			call_helper(c, H_FMPY, s.from);
		} else if (kind == 1) {
			fixed(0);
			call_helper(c, H_VRND_SD, s.from);
		} else {
			if (zero)
				c.copy(C::X2, C::ZR, true);
			else
				c.load(C::X2, C::MP, ACC, 8);
			if (kind == 3)
				negate(C::X0);
			fixed(double_result ? 0 : ROUND_ZERO);
			call_helper(c, double_result ? H_VMAC_D : H_VMAC_S, s.from);
		}
		if (kind == 0 || (kind >= 2 && !double_result)) {
			if (op.dest)
				c.store(C::X0, C::MP, reg(op.dest), 4);
		} else if (to_accumulator) {
			c.store(C::X0, C::MP, ACC, 8);
		} else {
			pair_out(op.dest);
		}
		if (in.mem) {
			/* The parallel vld or vst: aligned on its size, else the
			 * handler of that part */
			const unsigned size = op.d ? 3 : 2;
			const int32_t pointer = in.mem == 1 ? at(&m_outp) : in.mem == 2 ? at(&m_in0p) : at(&m_in1p);
			C82MpSlow v;

			v.kind = C82MpSlow::VECTOR_MEMORY;
			v.k = k;
			c.load(C::X0, C::MP, pointer, 4);
			c.and_value(C::X16, C::X0, (1u << size) - 1, C::X17);
			c.emit(CBZ | (2 << 5) | C::X16);
			v.from.push_back(c.jump_ahead());
			if (in.mem == 1)
				write_data(c, op.c, size);
			call_helper(c, in.mem == 1 ? H_STORE8 + size : H_LOAD32 + size - 2, v.from);
			if (in.mem != 1)
				write_loaded(c, size, op.c);
			c.load(C::X16, C::MP, pointer, 4);
			c.add_value(C::X16, C::X16, 1u << size, false);
			c.store(C::X16, C::MP, pointer, 4);
			v.back = c.here();
			slow.push_back(std::move(v));
		}
		break;
	}
	default:
		return false;
	}
	s.back = c.here();
	slow.push_back(std::move(s));
	return true;
}

bool
C82Mp::write_block(Block &b, const std::vector<BlockStep> &steps, bool branch, bool end_in_slot, uint32_t next)
{
	C82MpCode &c = *m_code;
	using C = C82MpCode;
	const auto at = [this](const void *member) { return HostCode::place_in(this, member); };
	const int32_t IP = at(&m_ip), PC = at(&m_pc), CYCLES = at(&m_cycles), CHECK = at(&m_check),
	              SLOT_NEXT = at(&m_slot_next), IN_SLOT = at(&m_in_slot), RESUME_IP = at(&m_resume_ip),
	              RESUME_CODE = at(&m_resume_code);
	const size_t n = steps.size();
	struct Exit {
		HostCode::Jump jump;
		unsigned k;
		bool last = false;
	};
	std::vector<Exit> exits;
	std::vector<C82MpSlow> slow;
	std::vector<HostCode::Jump> kept;
	const auto cycles = [&](unsigned k) {
		const BlockStep &st = steps[k];

		return static_cast<uint32_t>(st.length / 4 + (is_branch(st.in.op) && st.in.annul ? 1 : 0));
	};
	const auto materialize = [&](unsigned k) {
		const BlockStep &st = steps[k];

		c.emit(sub64(C::X0, C::LIMIT, C::LEFT));
		c.add_value(C::X0, C::X0, cycles(k));
		c.store(C::X0, C::MP, CYCLES, 8);
		if (st.slot) {
			c.store(C::NEXT, C::MP, IP, 4);
			c.add_value(C::X0, C::NEXT, 4, false);
			c.store(C::X0, C::MP, PC, 4);
		} else {
			c.move(C::X0, st.ip + st.length);
			c.store(C::X0, C::MP, IP, 4);
			c.move(C::X0, st.ip + st.length + 4);
			c.store(C::X0, C::MP, PC, 4);
		}
		c.move(C::X0, st.slot ? 1 : 0);
		c.store(C::X0, C::MP, IN_SLOT, 1);
	};
	const auto after_call = [&](unsigned k) {
		c.load(C::X0, C::MP, CHECK, 1);
		c.emit(CBZ | (2 << 5) | C::X0);
		kept.push_back(c.jump_ahead());
		c.load(C::X9, C::MP, CYCLES, 8);
		c.emit(sub64(C::LEFT, C::LIMIT, C::X9));
		c.add_value(C::LEFT, C::LEFT, cycles(k));
	};
	const auto call = [&](unsigned k, uintptr_t target) {
		c.copy(C::X0, C::MP, true);
		c.move(C::X1, steps[k].ip);
		c.move(C::X2, steps[k].word | static_cast<uint64_t>(steps[k].imm) << 32, true);
		c.call_to(target);
	};
	/* x1 = &m_links[ip of w23], its ip compared with w23 */
	const auto link_of_next = [&] {
		c.emit(ubfx(2, 13) | (C::NEXT << 5) | C::X1);
		c.move(C::X2, reinterpret_cast<uintptr_t>(m_links.data()), true);
		c.emit(ADD | WIDE | (4 << 10) | (C::X1 << 16) | (C::X2 << 5) | C::X1);
		c.load(C::X2, C::X1, 0, 4);
		c.emit(cmp32(C::X2, C::NEXT));
	};
	static_assert(LINKS == 1u << 13 && sizeof(Link) == 16);

	c.writable();
	b.place = c.here();
	b.entries.assign(n, 0);
	for (unsigned k = 0; k < n; k++) {
		const BlockStep &st = steps[k];

		b.entries[k] = c.here();
		if (is_branch(st.in.op)) {
			write_branch(c, st);
		} else if (!write_body(c, steps, k, slow)) {
			materialize(k);
			call(k, reinterpret_cast<uintptr_t>(&C82Mp::block_step));
			after_call(k);
		}
		c.emit(SUBS_VALUE | WIDE | (cycles(k) << 10) | (C::LEFT << 5) | C::LEFT);
		exits.push_back({ c.far_jump_if(C::LE), k + 1, k + 1 == n });
	}

	const BlockStep *const br = branch ? &*std::find_if(steps.begin(), steps.end(),
	                                                    [](const BlockStep &st) { return is_branch(st.in.op); })
	                                   : nullptr;
	const bool known = !br || (br->in.form != C82Insn::REGISTER && br->in.op != C82Insn::JSR);
	std::vector<std::pair<HostCode::Jump, uint32_t>> sites;

	m_sites.clear();
	if (!end_in_slot && known) {
		if (br) {
			const uint32_t target = br->ip + 4 * br->op.imm;
			const uint32_t after = br->ip + br->length + (br->in.annul ? 0 : 4);
			const bool always = br->in.op == C82Insn::BSR || (br->in.op == C82Insn::BCND && br->op.a == 7);
			const bool never = br->in.op == C82Insn::BCND && br->op.a == 0;

			if (!always && !never) {
				c.move(C::X0, target);
				c.emit(cmp32(C::NEXT, C::X0));
				sites.emplace_back(c.far_jump_if(C::EQ), target);
			}
			sites.emplace_back(c.jump_ahead(), always ? target : after);
		} else {
			sites.emplace_back(c.jump_ahead(), next);
		}
	} else if (!end_in_slot) {
		link_of_next();
		exits.push_back({ c.far_jump_if(C::NE), static_cast<unsigned>(n) });
		c.load(C::X2, C::X1, 8, 8);
		c.emit(BR | (C::X2 << 5));
	} else {
		exits.push_back({ c.jump_ahead(), static_cast<unsigned>(n) });
	}

	c.cold();
	for (const auto &[jump, ip] : sites) {
		const uint32_t stub = c.here();

		c.bind(jump);
		c.move(C::X1, reinterpret_cast<uintptr_t>(&m_links[(ip >> 2) & (LINKS - 1)]), true);
		c.load(C::X2, C::X1, 0, 4);
		c.move(C::X3, ip);
		c.emit(cmp32(C::X2, C::X3));
		exits.push_back({ c.far_jump_if(C::NE), static_cast<unsigned>(n) });
		c.load(C::X2, C::X1, 8, 8);
		c.emit(BR | (C::X2 << 5));
		m_sites.push_back(Chain{ jump.from, stub, ip, 0 });
	}

	for (const C82MpSlow &sl : slow) {
		for (const HostCode::Jump &j : sl.from)
			c.bind(j);
		if (sl.kind == C82MpSlow::SIGNED_OVERFLOW) {
			if (sl.dest)
				c.store(C::X0, C::MP, at(&m_r[sl.dest]), 4);
			c.load(C::X0, C::MP, at(&m_intpen), 4);
			c.move(C::X1, INT_IO);
			c.emit(ORR | (C::X1 << 16) | (C::X0 << 5) | C::X0);
			c.store(C::X0, C::MP, at(&m_intpen), 4);
			c.move(C::X0, 1);
			c.store(C::X0, C::MP, CHECK, 1);
			materialize(sl.k);
			kept.push_back(c.jump_ahead());
			continue;
		}
		materialize(sl.k);
		call(sl.k, reinterpret_cast<uintptr_t>(sl.kind == C82MpSlow::HANDLER ? &C82Mp::block_step
		                                                                     : &C82Mp::block_vector_memory));
		after_call(sl.k);
		c.jump_back(sl.back);
	}

	c.align8();
	const uint32_t table = c.here();
	std::vector<HostCode::Jump> common;

	for (unsigned k = 0; k < n; k++) {
		const uint64_t code = c.address(b.entries[k]);

		c.emit(steps[k].ip);
		c.emit(0);
		c.emit(static_cast<uint32_t>(code));
		c.emit(static_cast<uint32_t>(code >> 32));
	}
	for (const Exit &e : exits) {
		c.bind(e.jump);
		if (e.k < n && !steps[e.k].slot) {
			c.move(C::X1, e.k);
			common.push_back(c.jump_ahead());
			continue;
		}
		if (e.k < n || end_in_slot) {
			c.move(C::X0, e.k < n ? steps[e.k].ip : next);
			c.store(C::X0, C::MP, IP, 4);
			c.store(C::NEXT, C::MP, PC, 4);
			c.move(C::X0, 1);
			c.store(C::X0, C::MP, SLOT_NEXT, 1);
		} else if (branch) {
			c.store(C::NEXT, C::MP, IP, 4);
			c.add_value(C::X0, C::NEXT, 4, false);
			c.store(C::X0, C::MP, PC, 4);
			if (e.last) {
				link_of_next();
				const HostCode::Jump none = c.jump_if(C::NE);
				c.store(C::NEXT, C::MP, RESUME_IP, 4);
				c.load(C::X2, C::X1, 8, 8);
				c.store(C::X2, C::MP, RESUME_CODE, 8);
				c.bind(none);
			}
		} else {
			c.move(C::X0, next);
			c.store(C::X0, C::MP, IP, 4);
			c.move(C::X0, next + 4);
			c.store(C::X0, C::MP, PC, 4);
			if (e.last) {
				c.move(C::X1, reinterpret_cast<uintptr_t>(&m_links[(next >> 2) & (LINKS - 1)]), true);
				c.load(C::X2, C::X1, 0, 4);
				c.move(C::X3, next);
				c.emit(cmp32(C::X2, C::X3));
				const HostCode::Jump none = c.jump_if(C::NE);
				c.store(C::X3, C::MP, RESUME_IP, 4);
				c.load(C::X2, C::X1, 8, 8);
				c.store(C::X2, C::MP, RESUME_CODE, 8);
				c.bind(none);
			}
		}
		c.jump_back(c.leave_left());
	}
	if (!common.empty()) {
		for (const HostCode::Jump &j : common)
			c.bind(j);
		c.move(C::X2, c.address(table), true);
		c.emit(ADD | WIDE | (4 << 10) | (C::X1 << 16) | (C::X2 << 5) | C::X2);
		c.load(C::X9, C::X2, 0, 4);
		c.store(C::X9, C::MP, IP, 4);
		c.add_value(C::X10, C::X9, 4, false);
		c.store(C::X10, C::MP, PC, 4);
		c.store(C::X9, C::MP, RESUME_IP, 4);
		c.load(C::X10, C::X2, 8, 8);
		c.store(C::X10, C::MP, RESUME_CODE, 8);
		c.jump_back(c.leave_left());
	}
	for (const HostCode::Jump &j : kept)
		c.bind(j);
	if (!kept.empty())
		c.jump_back(c.leave_kept());
	c.hot();
	c.ready();
	return true;
}

} /* namespace odin */

#endif
