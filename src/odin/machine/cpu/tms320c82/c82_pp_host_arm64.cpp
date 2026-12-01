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

/* The PP's memory accesses and slow paths in AArch64 code, as
 * c82_pp_host_exec.cpp writes them for x86-64 */

#include "odin/machine/cpu/tms320c82/c82_pp_host.hpp"

#include <array>
#include <bit>
#include <initializer_list>
#include <utility>
#include <vector>

#include "odin/machine/cpu/tms320c82/c82_pp.hpp"
#include "odin/machine/cpu/tms320c82/tms320c82.hpp"

#if defined(ODIN_HOST_AARCH64)

#include "odin/machine/core/arm64_encode.hpp"

namespace odin {

using namespace arm64;

namespace {

using C = C82PpCode;

constexpr uint8_t ACCESS[2] = { 24, 25 };

void
rrr(C82PpCode &c, uint32_t code, uint8_t rd, uint8_t rn, uint8_t rm)
{
	c.emit(code | (uint32_t{ rm } << 16) | (uint32_t{ rn } << 5) | rd);
}

/* The x86-64 writer's registers here: eax w0, ecx w1, edx w2, r8d-r11d
 * w8-w11, r12d (the condition) w26 */
constexpr uint8_t X8 = 8, COND = 26;

constexpr uint32_t SR_NCVZ = 0xF0000000u;

constexpr uint32_t BIC = 0x0A200000, EON = 0x4A200000, CSINV = 0x5A800000, MADD = 0x1B000000,
	REV = 0x5AC00800, REV16 = 0x5AC00400;

constexpr std::array<uint32_t, 128> EXPAND = [] {
	std::array<uint32_t, 128> t{};

	for (unsigned msize = 0; msize < 8; msize++)
		for (unsigned flags = 0; flags < 16; flags++) {
			uint32_t v = 0;

			if (msize == 4) {
				for (unsigned k = 0; k < 4; k++)
					if ((flags >> k) & 1)
						v |= 0xFFu << (8 * k);
			} else if (msize == 5) {
				v = ((flags & 2) ? 0xFFFF0000u : 0) | ((flags & 1) ? 0xFFFFu : 0);
			} else if (msize == 6) {
				v = (flags & 1) ? 0xFFFFFFFFu : 0;
			}
			t[msize << 4 | flags] = v;
		}
	return t;
}();

/* d = s op value, through x16 when the value is no mask */
void
logic_value(C82PpCode &c, uint32_t code_value, uint32_t code_reg, uint8_t d, uint8_t s, uint32_t value)
{
	uint32_t n, r, m;

	if (logical_mask(value, false, n, r, m)) {
		c.emit(code_value | (r << 16) | (m << 10) | (uint32_t{ s } << 5) | d);
	} else {
		c.move(C::X16, value);
		rrr(c, code_reg, d, s, C::X16);
	}
}

struct Val {
	bool k = false;
	uint32_t v = 0;
	uint8_t reg = 0;
	bool inv = false, temp = false;
};

Val
konst(uint32_t v)
{
	Val x;

	x.k = true;
	x.v = v;
	return x;
}

Val
in_reg(uint8_t r)
{
	Val x;

	x.reg = r;
	return x;
}

Val
inverse(Val x)
{
	if (x.k)
		x.v = ~x.v;
	else
		x.inv = !x.inv;
	return x;
}

struct Alu {
	C82PpCode &c;
	std::vector<uint8_t> pool;

	Val fresh()
	{
		Val t;

		t.reg = pool.back();
		t.temp = true;
		pool.pop_back();
		return t;
	}
	void release(const Val &x, std::initializer_list<Val> live)
	{
		if (x.k || !x.temp)
			return;
		for (const Val &l : live)
			if (!l.k && l.reg == x.reg)
				return;
		pool.push_back(x.reg);
	}
	void into(uint8_t dst, const Val &x)
	{
		if (x.k)
			c.move(dst, x.v);
		else if (x.inv)
			rrr(c, ORN, dst, C::ZR, x.reg);
		else if (x.reg != dst)
			c.copy(dst, x.reg);
	}
	Val copy(const Val &x)
	{
		Val t = fresh();

		into(t.reg, x);
		return t;
	}
	Val and_(Val x, Val y)
	{
		if (x.k && y.k)
			return konst(x.v & y.v);
		if (y.k)
			std::swap(x, y);
		if (x.k) {
			if (!x.v)
				return konst(0);
			if (x.v == ~0u)
				return y;
			Val t = copy(y);
			logic_value(c, AND_VALUE, AND, t.reg, t.reg, x.v);
			return t;
		}
		if (x.reg == y.reg)
			return x.inv == y.inv ? x : konst(0);

		Val t = fresh();

		if (x.inv && y.inv) {
			rrr(c, ORR, t.reg, x.reg, y.reg);
			t.inv = true;
			return t;
		}
		if (x.inv)
			std::swap(x, y);
		rrr(c, y.inv ? BIC : AND, t.reg, x.reg, y.reg);
		return t;
	}
	Val xor_(Val x, Val y)
	{
		if (x.k && y.k)
			return konst(x.v ^ y.v);
		if (y.k)
			std::swap(x, y);
		if (x.k) {
			if (!x.v)
				return y;
			if (x.v == ~0u)
				return inverse(y);
			Val t = copy(y);
			logic_value(c, EOR_VALUE, EOR, t.reg, t.reg, x.v);
			return t;
		}
		if (x.reg == y.reg)
			return konst(x.inv == y.inv ? 0 : ~0u);

		Val t = fresh();

		rrr(c, EOR, t.reg, x.reg, y.reg);
		t.inv = x.inv != y.inv;
		return t;
	}
};

struct Writer {
	C82PpCode &c;
	int32_t r, written, spoiled, ram, watched, sr, mf, iprs, new_pc, new_pc_bits, pc_written;
	unsigned pp;
	uint32_t next;
	uint32_t pc = 0, ipa = 0, ipe = 0;
	int32_t inten = 0, intflg = 0, lctl = 0, lc = 0, lr = 0, ls = 0, le = 0, lc_written = 0, comm = 0;
	unsigned s1_special = 0;
	uintptr_t comm_written = 0, loops_written = 0;

	int32_t reg_at(unsigned slot) const { return r + 4 * static_cast<int32_t>(slot); }
	/* x3 = &the slot plus 4 w26 (a pair picked by the condition) */
	void pair_at(unsigned slot)
	{
		c.add_value(C::X3, C::PP, reg_at(slot));
		c.emit(ADD | WIDE | (2 << 10) | (uint32_t{ COND } << 16) | (C::X3 << 5) | C::X3);
	}
	void get(uint8_t dst, unsigned code) { c.load(dst, C::PP, reg_at(c82_pp_regs::READ_SLOT[code]), 4); }

	void put(unsigned code, uint8_t src, bool careful)
	{
		if (c82_pp_regs::WRITE_KEEP[code] != ~0u)
			logic_value(c, AND_VALUE, AND, src, src, c82_pp_regs::WRITE_KEEP[code]);
		c.store(src, C::PP, reg_at(c82_pp_regs::WRITE_SLOT[code]), 4);
		if (!careful)
			return;
		if (const uint64_t mark = c82_pp_regs::WRITE_MARK[code]) {
			c.load(C::X16, C::PP, written, 8);
			c.move(C::X17, mark, true);
			rrr(c, ORR | WIDE, C::X16, C::X16, C::X17);
			c.store(C::X16, C::PP, written, 8);
		}
	}

	static bool readable(unsigned code)
	{
		return code < 0x28 || code == 0x29 || code == 0x2A || (code >= 0x38 && code <= 0x3F) ||
		       (code >= 0x60 && code <= 0x76 && (code & 3) != 3 && (code < 0x68 || code >= 0x70));
	}
	void get_any(uint8_t dst, unsigned code)
	{
		int32_t at = 0;

		switch (code) {
		case 0x38:
			c.move(dst, pc);
			return;
		case 0x39:
			c.move(dst, ipa);
			return;
		case 0x3A:
			c.move(dst, ipe);
			return;
		case 0x29:
			at = sr;
			break;
		case 0x2A:
			at = mf;
			break;
		case 0x3B:
			at = iprs;
			break;
		case 0x3C:
			at = inten;
			break;
		case 0x3D:
			at = intflg;
			break;
		case 0x3E:
			at = comm;
			break;
		case 0x3F:
			at = lctl;
			break;
		default:
			if (code < 0x28) {
				get(dst, code);
				return;
			}
			at = (code < 0x64 ? lc : code < 0x70 ? lr : code < 0x74 ? ls : le) + 4 * static_cast<int32_t>(code & 3);
			break;
		}
		c.load(dst, C::PP, at, 4);
	}

	static bool writable(unsigned code, bool lone)
	{
		if (code < 0x28 || code == 0x2A || code == 0x38 || code == 0x39 || code == 0x3B || code == 0x3C ||
		    (code >= 0x60 && code <= 0x72 && (code & 3) != 3 && (code < 0x68 || code >= 0x70)))
			return true;
		return lone && (code == 0x3E || code == 0x3F || (code >= 0x68 && code <= 0x6E && (code & 3) != 3) ||
		                (code >= 0x74 && code <= 0x76));
	}
	void call(uintptr_t helper, uint8_t src)
	{
		c.copy(C::X1, src);
		c.copy(C::X0, C::PP, true);
		c.call_to(helper);
	}
	void update(int32_t place, uint32_t code_value, uint32_t code_reg, uint32_t value)
	{
		c.load(C::X17, C::PP, place, 4);
		logic_value(c, code_value, code_reg, C::X17, C::X17, value);
		c.store(C::X17, C::PP, place, 4);
	}
	void put_value(int32_t place, uint32_t value)
	{
		c.move(C::X17, value);
		c.store(C::X17, C::PP, place, 4);
	}

	void write(unsigned code, uint8_t src, bool careful)
	{
		if (code < 0x28) {
			put(code, src, careful);
			return;
		}

		const int32_t n4 = 4 * static_cast<int32_t>(code & 3);
		const uint32_t bit = 1u << (code & 3);

		switch (code) {
		case 0x38:
			put_value(iprs, next);
			[[fallthrough]];
		case 0x39:
			c.store(src, C::PP, new_pc, 4);
			c.store(C::ZR, C::PP, new_pc_bits, 4);
			c.move(C::X17, 1);
			c.store(C::X17, C::PP, pc_written, 1);
			return;
		case 0x2A:
			c.store(src, C::PP, mf, 4);
			return;
		case 0x3B:
			c.store(src, C::PP, iprs, 4);
			return;
		case 0x3C:
			c.store(src, C::PP, inten, 4);
			return;
		case 0x3E:
			call(comm_written, src);
			return;
		case 0x3F:
			logic_value(c, AND_VALUE, AND, src, src, 0xFFF);
			c.store(src, C::PP, lctl, 4);
			call(loops_written, src);
			return;
		case 0x60:
		case 0x61:
		case 0x62:
			c.store(src, C::PP, lc + n4, 4);
			update(lc_written, ORR_VALUE, ORR, bit);
			return;
		case 0x70:
		case 0x71:
		case 0x72:
			c.store(src, C::PP, ls + n4, 4);
			return;
		case 0x74:
		case 0x75:
		case 0x76:
			c.store(src, C::PP, le + n4, 4);
			call(loops_written, src);
			return;
		default:
			c.store(src, C::PP, lr + n4, 4);
			c.store(src, C::PP, lc + n4, 4);
			update(lc_written, ORR_VALUE, ORR, bit);
			if (code < 0x68)
				return;
			put_value(ls + n4, next);
			if (code < 0x6C)
				put_value(le + n4, next);
			update(lctl, AND_VALUE, AND, ~(0xFu << (4 * (code & 3))));
			update(lctl, ORR_VALUE, ORR, (8u | ((code & 3) + 1)) << (4 * (code & 3)));
			call(loops_written, src);
			return;
		}
	}

	void divert(int32_t address)
	{
		c.load(C::X2, C::PP, address, 4);
		c.emit(lsr(12) | (C::X2 << 5) | C::X2);
		std::vector<HostCode::Jump> local;

		for (uint32_t block : { pp, 8 + pp, 0x1000 + pp }) {
			c.move(C::X16, block);
			rrr(c, SUBS, C::ZR, C::X2, C::X16);
			local.push_back(c.jump_if(C::EQ));
		}
		c.emit(SUB_VALUE | WIDE | (1 << 10) | (C::LEFT << 5) | C::LEFT);
		for (const HostCode::Jump &j : local)
			c.bind(j);
	}

	void ram_base() { c.add_value(C::X3, C::PP, ram); }

	void load(uint8_t dst, uint8_t access, unsigned size, bool sign)
	{
		ram_base();
		if (size == 0) {
			c.emit(indexed(sign ? LDRSB : LDRB) | (uint32_t{ access } << 16) | (C::X3 << 5) | dst);
		} else if (size == 1) {
			c.emit(indexed(LDRH) | (uint32_t{ access } << 16) | (C::X3 << 5) | dst);
			c.emit(REV16 | (uint32_t{ dst } << 5) | dst);
			if (sign)
				c.emit(SBFM | (15 << 10) | (uint32_t{ dst } << 5) | dst);
		} else {
			c.emit(indexed(LDR_W) | (uint32_t{ access } << 16) | (C::X3 << 5) | dst);
			c.emit(REV | (uint32_t{ dst } << 5) | dst);
		}
	}

	void store(uint8_t src, uint8_t access, unsigned size)
	{
		c.move(C::X16, 1);
		c.store(C::X16, C::PP, spoiled, 1);
		ram_base();
		if (size == 0) {
			c.emit(indexed(STRB) | (uint32_t{ access } << 16) | (C::X3 << 5) | src);
		} else if (size == 1) {
			c.emit(REV16 | (uint32_t{ src } << 5) | src);
			c.emit(indexed(STRH) | (uint32_t{ access } << 16) | (C::X3 << 5) | src);
		} else {
			c.emit(REV | (uint32_t{ src } << 5) | src);
			c.emit(indexed(STR_W) | (uint32_t{ access } << 16) | (C::X3 << 5) | src);
		}
	}

	enum Cin : unsigned { CIN_0, CIN_1, CIN_SR, CIN_C, CIN_NOT_C };

	/* w0 = the ALU's result, w9 its N C V Z in bits 31-28; w2, w8, w10
	 * hold b, a, c when they are registers */
	void alu(uint8_t f, bool arith, Val a, Val b, Val cv, unsigned cin)
	{
		Alu u{ c, { C::X1, C::X11, C::X9, C::X0 } };
		const auto m = [f](unsigned k) { return 0u - ((f >> k) & 1u); };
		const uint32_t f0 = m(0), f1 = m(0) ^ m(2), f2 = m(4), f3 = m(4) ^ m(6);
		const uint32_t f4 = m(1), f5 = m(1) ^ m(3), f6 = m(5), f7 = m(5) ^ m(7);
		const Val u0 = u.xor_(konst(f0), u.and_(konst(f1), b)), v0 = u.xor_(konst(f2), u.and_(konst(f3), b));
		const Val u1 = u.xor_(konst(f4), u.and_(konst(f5), b)), v1 = u.xor_(konst(f6), u.and_(konst(f7), b));
		const Val x0 = u.and_(u.xor_(u0, v0), cv);
		const Val p0 = u.xor_(u0, x0);

		u.release(x0, { p0 });
		if (arith && f4 == ~f0 && f5 == f1 && f6 == ~f2 && f7 == f3) {
			sum(u, a, p0, cin);
			return;
		}

		const Val x1 = u.and_(u.xor_(u1, v1), cv);
		const Val p1 = u.xor_(u1, x1);

		u.release(x1, { p0, p1 });

		const Val q = u.xor_(p0, p1);

		u.release(p1, { p0, q });

		const Val y = u.and_(q, a);

		u.release(q, { p0, y });

		const Val p = u.xor_(p0, y);

		u.release(y, { p0, p });
		if (!arith) {
			u.release(p0, { p });
			u.into(C::X0, p);
			rrr(c, ANDS, C::ZR, C::X0, C::X0);
			c.emit(MRS_NZCV | C::X16);
			flags();
			return;
		}

		const Val g1 = u.and_(a, p0);

		u.release(p0, { p, g1 });

		const Val g = u.and_(g1, inverse(p));

		u.release(g1, { p, g });

		const Val x = u.xor_(g, p);

		u.release(p, { g, x });
		sum(u, x, g, cin);
	}

	void sum(Alu &u, const Val &x, const Val &y, unsigned cin)
	{
		Val t = u.copy(x);

		u.release(x, { t, y });

		Val v = y;

		if (!v.k && v.inv) {
			v = u.copy(y);
			u.release(y, { t, v });
		}
		/* The carry in C: 1 - x16 borrows nothing when x16 is 1 */
		switch (cin) {
		case CIN_1:
			rrr(c, SUBS, C::ZR, C::ZR, C::ZR);
			break;
		case CIN_SR:
			c.load(C::X16, C::PP, sr, 4);
			c.emit(ubfx(30, 1) | (C::X16 << 5) | C::X16);
			c.emit(SUBS_VALUE | (1 << 10) | (C::X16 << 5) | C::ZR);
			break;
		case CIN_C:
		case CIN_NOT_C:
			c.emit(AND_VALUE | (C::X10 << 5) | C::X16);
			if (cin == CIN_NOT_C)
				c.emit(EOR_VALUE | (C::X16 << 5) | C::X16);
			c.emit(SUBS_VALUE | (1 << 10) | (C::X16 << 5) | C::ZR);
			break;
		default:
			break;
		}
		uint8_t operand = v.reg;

		if (v.k) {
			c.move(C::X17, v.v);
			operand = C::X17;
		}
		rrr(c, cin == CIN_0 ? ADDS : ADCS, t.reg, t.reg, operand);
		c.emit(MRS_NZCV | C::X16);
		if (t.reg != C::X0)
			c.copy(C::X0, t.reg);
		flags();
	}

	/* w9 = N C V Z in bits 31-28 from N Z C V in x16 */
	void flags()
	{
		c.emit(AND_VALUE | (1 << 16) | (0 << 10) | (C::X16 << 5) | C::X9);		/* and w9, w16, 0x80000000 */
		c.emit(lsl(1) | (C::X16 << 5) | C::X17);
		c.emit(AND_VALUE | (3 << 16) | (1 << 10) | (C::X17 << 5) | C::X17);		/* and w17, w17, 0x60000000 */
		rrr(c, ORR, C::X9, C::X9, C::X17);
		c.emit(lsr(2) | (C::X16 << 5) | C::X17);
		c.emit(AND_VALUE | (4 << 16) | (0 << 10) | (C::X17 << 5) | C::X17);		/* and w17, w17, 0x10000000 */
		rrr(c, ORR, C::X9, C::X9, C::X17);
	}

	void du(const C82PpOp &op, unsigned cls, bool arith, unsigned x, bool careful, C82PpSlow &s)
	{
		if (x)
			slow_unless_ram(s, ACCESS[0], x == 2);
		if (op.has(C82PpOp::READS_COND))
			condition(op.cond);
		base1(op, cls, arith, s);
		writes(op, x, careful);
	}

	/* w26 = the condition `code` holds on N C V Z (table 8-36) */
	void condition(unsigned code)
	{
		uint32_t mask = 0;

		for (unsigned n = 0; n < 16; n++)
			if ((c82_pp_regs::CONDITIONS[n] >> (code & 15)) & 1)
				mask |= 1u << n;
		c.load(C::X0, C::PP, sr, 4);
		c.emit(lsr(28) | (C::X0 << 5) | C::X0);
		c.move(C::X1, mask);
		rrr(c, LSRV, COND, C::X1, C::X0);
		c.emit(AND_VALUE | (uint32_t{ COND } << 5) | COND);
	}

	void base1(const C82PpOp &op, unsigned cls, bool arith, C82PpSlow &s)
	{
		const bool imm = op.has(C82PpOp::SRC2_IMM);
		const int32_t s2_at = reg_at(0x20 | op.src2), d0_at = reg_at(0x20);

		if (cls == 0 || cls == 5) {
			c.load(C::X16, C::PP, sr, 1);
			c.emit(AND_VALUE | (26 << 16) | (0 << 10) | (C::X16 << 5) | C::X16);	/* and w16, w16, 0x40 */
			s.from.push_back(c.jump_if_zero(C::X16, false));
		}
		const auto s1_into = [&](uint8_t dst) {
			if (s1_special) {
				get_any(dst, s1_special);
				return;
			}
			if (op.has(C82PpOp::S1_PAIR)) {
				pair_at(op.s1_slot);
				c.load(dst, C::X3, 0, 4);
				return;
			}
			c.load(dst, C::PP, reg_at(op.s1_slot), 4);
		};

		Val b = in_reg(C::X2);
		bool by_cl = false;
		unsigned by = 0;

		if (cls == 7) {
			if (imm) {
				b = konst(std::rotl(1u, static_cast<int>(op.imm & 31)));
			} else {
				c.move(C::X2, 1);
				c.load(C::X1, C::PP, s2_at, 4);
				by_cl = true;
			}
		} else {
			s1_into(C::X2);
			if (cls == 1 || cls == 4 || cls == 5) {
				c.load(C::X1, C::PP, d0_at, 4);
				by_cl = true;
			} else if (cls == 3) {
				if (imm) {
					by = op.imm & 31;
				} else {
					c.load(C::X1, C::PP, s2_at, 4);
					by_cl = true;
				}
			}
		}

		Val cv;

		if (cls == 2 || cls == 3 || cls == 4) {
			if (cls != 4 && imm) {
				const uint32_t n = op.imm & 31;

				cv = konst(n ? (1u << n) - 1 : op.has(C82PpOp::BANG) ? ~0u : 0);
			} else {
				if (cls == 2)
					c.load(C::X1, C::PP, s2_at, 4);
				c.emit(AND_VALUE | (4 << 10) | (C::X1 << 5) | C::X1);		/* and w1, w1, 31 */
				c.move(C::X10, 1);
				rrr(c, 0x1AC02000, C::X10, C::X10, C::X1);			/* lslv w10, w10, w1 */
				c.emit(SUB_VALUE | (1 << 10) | (C::X10 << 5) | C::X10);
				if (op.has(C82PpOp::BANG)) {
					c.emit(SUBS_VALUE | (C::X1 << 5) | C::ZR);
					rrr(c, CSINV | (static_cast<uint32_t>(C::NE) << 12), C::X16, C::ZR, C::ZR);
					rrr(c, ORR, C::X10, C::X10, C::X16);
				}
				cv = in_reg(C::X10);
			}
		} else if (cls == 0 || cls == 5) {
			const bool needed = (op.f[0] & 15) != (op.f[0] >> 4) || (op.f[1] & 15) != (op.f[1] >> 4) ||
			                    (arith && op.cin_sel == 2);

			cv = konst(0);
			if (needed) {
				c.load(C::X0, C::PP, sr, 4);
				c.emit(ubfx(3, 3) | (C::X0 << 5) | C::X0);
				c.emit(lsl(4) | (C::X0 << 5) | C::X0);
				c.load(C::X10, C::PP, mf, 4);
				c.emit(AND_VALUE | (3 << 10) | (C::X10 << 5) | C::X10);	/* and w10, w10, 15 */
				rrr(c, ORR, C::X0, C::X0, C::X10);
				c.move(C::X11, reinterpret_cast<uintptr_t>(EXPAND.data()), true);
				c.emit(indexed(LDR_W) | 0x1000 | (C::X0 << 16) | (C::X11 << 5) | C::X10);
				cv = in_reg(C::X10);
			}
		} else if (imm) {
			cv = konst(op.imm);
		} else {
			c.load(C::X10, C::PP, s2_at, 4);
			cv = in_reg(C::X10);
		}

		Val av = in_reg(X8);

		if (op.has(C82PpOp::A_ZERO))
			av = konst(0);
		else if (cls == 0 || cls == 4 || cls == 5)
			av = imm ? konst(op.imm) : (c.load(X8, C::PP, s2_at, 4), in_reg(X8));
		else if (cls == 7)
			s1_into(X8);
		else
			c.load(X8, C::PP, reg_at(0x20 | (op.dst & 7)), 4);

		const auto cin = [&](unsigned sign) -> unsigned {
			if (!arith)
				return CIN_0;
			if (op.cin_sel == 0)
				return op.cin_by_sign[sign] ? CIN_1 : CIN_0;
			if (op.cin_sel == 1)
				return CIN_SR;
			if (cv.k)
				return ((cv.v & 1) ^ op.has(C82PpOp::CN9)) ? CIN_1 : CIN_0;
			return op.has(C82PpOp::CN9) ? CIN_NOT_C : CIN_C;
		};
		const auto body = [&](unsigned sign) {
			if (by_cl) {
				/* rol by w1: ror by -w1 */
				rrr(c, SUB, C::X16, C::ZR, C::X1);
				rrr(c, RORV, C::X2, C::X2, C::X16);
			} else if (by) {
				c.emit(EXTR | (C::X2 << 16) | ((32 - by) << 10) | (C::X2 << 5) | C::X2);
			}
			alu(op.f[sign], arith, av, b, cv, cin(sign));
		};

		if (cls != 7 && (op.f[0] != op.f[1] || cin(0) != cin(1))) {
			c.emit(SUBS_VALUE | (C::X2 << 5) | C::ZR);
			const HostCode::Jump negative = c.jump_if(C::LT);
			body(0);
			const HostCode::Jump done = c.jump_ahead();
			c.bind(negative);
			body(1);
			c.bind(done);
		} else {
			body(0);
		}
	}

	void writes(const C82PpOp &op, unsigned x, bool careful)
	{
		if (x == 1) {
			load(C::X11, ACCESS[0], op.msize, op.has(C82PpOp::SIGN));
		} else if (x == 2) {
			get(C::X11, op.reg);
			store(C::X11, ACCESS[0], op.msize);
		}

		HostCode::Jump skip{ 0 };

		if (op.has(C82PpOp::R))
			skip = c.jump_if_zero(COND, true);
		if (op.has(C82PpOp::SETS_STATUS))
			status(op.protect());
		write(op.dst, C::X0, careful);
		if (op.has(C82PpOp::R))
			c.bind(skip);
		if (x == 1)
			put(op.reg, C::X11, careful);
	}

	void generic(const C82PpInsn &in, const C82PpOp &op, int32_t ea, bool careful, C82PpSlow &s)
	{
		static constexpr uint8_t VALUE[2] = { C::X10, C::X11 };
		bool pair = false;

		for (unsigned m = 0; m < in.mems; m++)
			slow_unless_ram(s, ACCESS[m], in.xfer[in.mem_order[m]].le == 0);
		for (unsigned k = 0; k < in.xfers; k++)
			pair |= in.xfer[k].pair;
		if (in.r || in.c || in.g || pair)
			condition(in.cond);

		const uint8_t dst = in.dst_code();
		const bool mpy = in.path == C82PpInsn::MPY_ADD;
		const bool same = mpy && in.dst2 == (dst & 7) && (dst & 0x78) == 0x20;

		if (in.path == C82PpInsn::BASE1) {
			base1(op, in.cls, in.arith, s);
		} else if (mpy && !same) {
			const unsigned code = in.src1_code();

			c.load(X8, C::PP, reg_at(0x20 | in.src2), 4);
			if (in.c && (code & 0x78) == 0x20) {
				pair_at(0x20 | (code & 6));
				c.load(C::X2, C::X3, 0, 4);
			} else {
				c.load(C::X2, C::PP, reg_at(c82_pp_regs::READ_SLOT[code]), 4);
			}

			Alu u{ c, { C::X1, C::X11, C::X9, C::X0 } };

			sum(u, in_reg(X8), (in.oper & 1) ? inverse(in_reg(C::X2)) : in_reg(C::X2), (in.oper & 1) ? CIN_1 : CIN_0);
		}
		if (mpy) {
			const bool sign = !(in.oper & 4);

			c.load(C::X1, C::PP, reg_at(0x20 | in.src3), 2, sign);
			c.load(C::X2, C::PP, reg_at(0x20 | in.src4), 2, sign);
			rrr(c, MADD | (31 << 10), C::X1, C::X1, C::X2);
		}
		if (in.move)
			get(X8, in.move_src);

		for (unsigned m = 0; m < in.mems; m++) {
			const unsigned k = in.mem_order[m];
			const C82PpXfer &t = in.xfer[k];

			if (t.divert)
				divert(ea + 4 * static_cast<int32_t>(k));
			if (t.le == 0) {
				const unsigned slot = c82_pp_regs::READ_SLOT[t.pair ? (t.reg & ~1u) : t.reg];

				if (t.pair) {
					pair_at(slot);
					c.load(C::X2, C::X3, 0, 4);
				} else {
					c.load(C::X2, C::PP, reg_at(slot), 4);
				}
				store(C::X2, ACCESS[m], t.msize);
			} else {
				load(VALUE[k], ACCESS[m], t.msize, t.le & 1);
			}
		}

		HostCode::Jump skip{ 0 };

		if (in.path != C82PpInsn::NO_DU && in.r)
			skip = c.jump_if_zero(COND, true);
		if (in.path == C82PpInsn::BASE1) {
			if (in.sets_status)
				status(in.protect);
			write(dst, C::X0, careful);
		} else if (mpy) {
			if (!same)
				status(in.protect);
			put(0x20 | in.dst2, C::X1, careful);
			if (!same)
				put(dst, C::X0, careful);
		}
		if (in.path != C82PpInsn::NO_DU && in.r)
			c.bind(skip);

		for (unsigned j = 0; j < in.writes; j++) {
			const unsigned k = in.write_order[j];
			const C82PpXfer &t = in.xfer[k];
			const bool when = t.global && in.g;
			HostCode::Jump no{ 0 };
			uint8_t value = VALUE[k];

			if (when)
				no = c.jump_if_zero(COND, true);
			if (t.le == 1) {
				c.load(C::X2, C::PP, ea + 4 * static_cast<int32_t>(k), 4);
				if (t.size == 0)
					c.emit(SBFM | (7 << 10) | (C::X2 << 5) | C::X2);
				else if (t.size == 1)
					c.emit(SBFM | (15 << 10) | (C::X2 << 5) | C::X2);
				value = C::X2;
			}
			put(t.reg, value, careful);
			if (when)
				c.bind(no);
		}
		if (in.move) {
			HostCode::Jump no{ 0 };

			if (in.g)
				no = c.jump_if_zero(COND, true);
			put(in.move_dst, X8, careful);
			if (in.g)
				c.bind(no);
		}
	}

	void status(uint32_t protect)
	{
		const uint32_t set = SR_NCVZ & ~protect;

		if (!set)
			return;
		c.load(C::X17, C::PP, sr, 4);
		logic_value(c, AND_VALUE, AND, C::X17, C::X17, ~set);
		if (set != SR_NCVZ)
			logic_value(c, AND_VALUE, AND, C::X9, C::X9, set);
		rrr(c, ORR, C::X17, C::X17, C::X9);
		c.store(C::X17, C::PP, sr, 4);
	}

	void slow_unless_ram(C82PpSlow &s, uint8_t access, bool write)
	{
		c.emit(SUBS_VALUE | WIDE | (uint32_t{ access } << 5) | C::ZR);
		s.from.push_back(c.jump_if(C::LT));
		if (!write)
			return;
		c.emit(lsr(12) | (uint32_t{ access } << 5) | C::X1);
		c.add_value(C::X3, C::PP, watched);
		c.emit(indexed(LDR_X) | 0x1000 | (C::X1 << 16) | (C::X3 << 5) | C::X2);
		c.emit(lsr(6) | (uint32_t{ access } << 5) | C::X1);
		rrr(c, LSRV | WIDE, C::X2, C::X2, C::X1);
		c.emit(AND_VALUE | WIDE | (1 << 22) | (C::X2 << 5) | C::X2);
		s.watched.push_back(c.jump_if_zero(C::X2, false, true));
	}
};

} /* namespace */

void
C82Pp::write_memory(C82PpCode &c, const BlockStep &st, unsigned k, bool handler, std::vector<C82PpSlow> &slow,
                    std::vector<uint32_t> &stops)
{
	const unsigned se = (k & 1) ^ 1;
	const int32_t internal = HostCode::place_in(this, m_nat_internal.data());

	for (unsigned m = 0; m < st.mems; m++) {
		const uint8_t access = ACCESS[m];
		C82PpSlow s;

		c.load(C::X0, C::PP, HostCode::place_in(this, &m_nat_ea[se][st.mem_x[m]]), 4);
		if (st.mem_size[m])
			c.and_value(C::X0, C::X0, ~((1u << st.mem_size[m]) - 1), C::X16);
		c.move(C::X1, 0x02000000u);
		rrr(c, SUBS, C::ZR, C::X0, C::X1);
		s.from.push_back(c.jump_if(C::HS));
		c.emit(lsr(12) | (C::X0 << 5) | C::X1);
		c.add_value(C::X3, C::PP, internal);
		c.emit(indexed(LDRSH) | 0x1000 | (C::X1 << 16) | (C::X3 << 5) | C::X1);
		c.emit(SUBS_VALUE | (C::X1 << 5) | C::ZR);
		stops.push_back(c.jump_if(C::LT).from);
		c.and_value(C::X0, C::X0, 0xFFF, C::X16);
		rrr(c, ADD | WIDE, access, C::X0, C::X1);

		const bool store = (st.mem_store >> m) & 1;
		C82PpSlow w;

		if (store && handler) {
			c.load(C::X0, C::PP, HostCode::place_in(this, &m_alone), 1);
			w.from.push_back(c.jump_if_zero(C::X0, false));
		}
		s.back = c.here();
		s.k = k;
		s.se = se;
		s.reg = access;
		s.store = store;
		slow.push_back(s);
		if (store && handler) {
			w.back = s.back;
			w.k = k;
			w.reg = access;
			w.watch = true;
			slow.push_back(w);
		}
	}
}


unsigned
C82Pp::exec_plan(const BlockStep &st) const
{
	const C82PpOp &op = *st.eop;
	unsigned plan = PLAN_WRITTEN;

	switch (st.form) {
	case C82PpInsn::FORM_GENERIC: {
		const C82PpInsn &in = *st.ein;
		const bool lone = !in.xfers && !in.move;
		bool simple = !in.illegal && !in.fmove && in.mems == st.mems &&
		              (in.path == C82PpInsn::NO_DU || in.path == C82PpInsn::MPY_ADD || in.path == C82PpInsn::BASE1);

		if (in.path == C82PpInsn::MPY_ADD && (in.dst_code() >= 0x28 || in.src1_code() >= 0x28))
			simple = false;
		if (in.path == C82PpInsn::BASE1 &&
		    (!Writer::writable(in.dst_code(), lone) || (in.s1_special && !Writer::readable(in.src1_code()))))
			simple = false;
		if (in.path == C82PpInsn::BASE1 && in.s1_special && in.src1_code() == 0x3E)
			plan |= PLAN_COMM_READ;
		if (in.path == C82PpInsn::BASE1 && in.dst_code() == 0x3E)
			plan |= PLAN_COMM_WRITE;
		if (in.move && (in.move_src >= 0x28 || in.move_dst >= 0x28 || in.move_dst == 0xF))
			simple = false;
		for (unsigned x = 0; x < in.xfers; x++)
			if (in.xfer[x].pcload || in.xfer[x].reg >= 0x28)
				simple = false;
		if (!simple)
			return 0;
		break;
	}
	case C82PpInsn::FORM_LOAD:
	case C82PpInsn::FORM_LEA:
		if (!Writer::writable(op.reg, true) || op.has(C82PpOp::DIVERT))
			return 0;
		if (op.reg == 0x3E)
			plan |= PLAN_COMM_WRITE;
		break;
	case C82PpInsn::FORM_STORE:
		if (!Writer::readable(op.reg) || op.has(C82PpOp::DIVERT))
			return 0;
		if (op.reg == 0x3E)
			plan |= PLAN_COMM_READ;
		break;
	default:
		if (st.form < C82PpInsn::FORM_DU || st.form >= C82PpInsn::FORM_LEA ||
		    !Writer::writable(op.dst, st.ein->shape == C82PpInsn::DU) ||
		    (st.ein->shape != C82PpInsn::DU && (op.reg >= 0x28 || op.has(C82PpOp::DIVERT))))
			return 0;
		if (op.dst == 0x3E)
			plan |= PLAN_COMM_WRITE;
		break;
	}
	return plan;
}

bool
C82Pp::write_exec(C82PpCode &c, const BlockStep &st, unsigned k, uint32_t pc, uint32_t ipa, uint32_t ipe, bool frame,
                  std::vector<C82PpSlow> &slow)
{
	const C82PpOp &op = *st.eop;
	const unsigned se = (k & 1) ^ 1, flags = st.flags;
	const bool careful = flags & CAREFUL;
	const Tms320c82::RamMap map = m_chip.ram_map();
	Writer w{ c,
		  HostCode::place_in(this, m_r.data()),
		  HostCode::place_in(this, &m_written),
		  HostCode::place_in(this, &m_park.spoiled),
		  HostCode::place_in(this, map.ram),
		  HostCode::place_in(this, map.watched),
		  HostCode::place_in(this, &m_sr),
		  HostCode::place_in(this, &m_mf),
		  HostCode::place_in(this, &m_iprs),
		  HostCode::place_in(this, &m_new_pc),
		  HostCode::place_in(this, &m_new_pc_bits),
		  HostCode::place_in(this, &m_pc_written),
		  m_number,
		  (pc & ~7u) + 8 };
	const auto ea = [this, se](unsigned x) { return HostCode::place_in(this, &m_nat_ea[se][x]); };
	const unsigned plan = exec_plan(st);

	if (!(plan & PLAN_WRITTEN))
		return false;
	w.pc = pc;
	w.ipa = ipa;
	w.ipe = ipe;
	w.inten = HostCode::place_in(this, &m_inten);
	w.intflg = HostCode::place_in(this, &m_intflg);
	w.lctl = HostCode::place_in(this, &m_lctl);
	w.lc = HostCode::place_in(this, m_lc.data());
	w.lr = HostCode::place_in(this, m_lr.data());
	w.ls = HostCode::place_in(this, m_ls.data());
	w.le = HostCode::place_in(this, m_le.data());
	w.lc_written = HostCode::place_in(this, &m_lc_written);
	w.comm = HostCode::place_in(this, &m_nat_comm);
	w.comm_written = reinterpret_cast<uintptr_t>(&C82Pp::comm_written);
	w.loops_written = reinterpret_cast<uintptr_t>(&C82Pp::loops_written);
	if (st.form == C82PpInsn::FORM_GENERIC && st.ein->path == C82PpInsn::BASE1 && st.ein->s1_special)
		w.s1_special = st.ein->src1_code();
	if (plan & PLAN_COMM_READ) {
		c.copy(C::X0, C::PP, true);
		c.call_to(reinterpret_cast<uintptr_t>(&C82Pp::comm_read));
	}

	C82PpSlow s;

	s.handler = true;
	s.frame = frame;
	s.pc = pc;
	s.ipa = ipa;
	s.ipe = ipe;
	s.protect = op.protect();
	s.k = k;
	s.se = se;
	s.memory = flags & MEMORY;
	s.form = st.form;
	s.op = st.eop;
	s.in = st.ein;
	if (st.form == C82PpInsn::FORM_LOAD || st.form == C82PpInsn::FORM_STORE)
		w.slow_unless_ram(s, ACCESS[0], st.form == C82PpInsn::FORM_STORE);

	switch (st.form) {
	case C82PpInsn::FORM_LOAD:
		w.load(C::X0, ACCESS[0], op.msize, op.has(C82PpOp::SIGN));
		w.write(op.reg, C::X0, careful);
		break;
	case C82PpInsn::FORM_STORE:
		w.get_any(C::X0, op.reg);
		w.store(C::X0, ACCESS[0], op.msize);
		break;
	case C82PpInsn::FORM_LEA:
		c.load(C::X0, C::PP, ea(0), 4);
		if (op.msize == 0)
			c.emit(SBFM | (7 << 10) | (C::X0 << 5) | C::X0);
		else if (op.msize == 1)
			c.emit(SBFM | (15 << 10) | (C::X0 << 5) | C::X0);
		w.write(op.reg, C::X0, careful);
		break;
	case C82PpInsn::FORM_GENERIC:
		w.generic(*st.ein, op, ea(0), careful, s);
		break;
	default:
		w.du(op, st.ein->cls, st.ein->arith, st.ein->shape - C82PpInsn::DU, careful, s);
		break;
	}
	s.back = c.here();
	if (!s.from.empty() || !s.watched.empty())
		slow.push_back(s);
	return true;
}

void
C82Pp::write_slow(C82PpCode &c, const C82PpSlow &s, std::vector<uint32_t> &stops)
{
	const int32_t alone = HostCode::place_in(this, &m_alone);

	if (!s.watched.empty()) {
		for (const HostCode::Jump &j : s.watched)
			c.bind(j);
		c.load(C::X16, C::PP, alone, 1);
		stops.push_back(c.jump_if_zero(C::X16, false).from);
	}
	for (const HostCode::Jump &j : s.from)
		c.bind(j);
	if (s.handler) {
		if (s.frame)
			write_frame(c, s.pc, s.ipa, s.ipe, s.protect);
		c.copy(C::X0, C::PP, true);
		c.move(C::X1, reinterpret_cast<uintptr_t>(s.op), true);
		c.move(C::X2, reinterpret_cast<uintptr_t>(s.in), true);
		c.add_value(C::X3, C::PP, HostCode::place_in(this, &m_nat_ea[s.se][0]));
		c.call_to(reinterpret_cast<uintptr_t>(EXEC[s.form]));
		if (s.memory) {
			const int32_t extra = HostCode::place_in(this, &m_extra);

			c.load(C::X0, C::PP, extra, 4);
			rrr(c, SUB | WIDE, C::LEFT, C::LEFT, C::X0);
			c.store(C::ZR, C::PP, extra, 4);
		}
	} else if (s.watch) {
		const int32_t watched = HostCode::place_in(this, m_chip.ram_map().watched);

		c.emit(lsr(12) | (s.reg << 5) | C::X1);
		c.add_value(C::X3, C::PP, watched);
		c.emit(indexed(LDR_X) | 0x1000 | (C::X1 << 16) | (C::X3 << 5) | C::X2);
		c.emit(lsr(6) | (s.reg << 5) | C::X1);
		rrr(c, LSRV | WIDE, C::X2, C::X2, C::X1);
		c.emit(AND_VALUE | WIDE | (1 << 22) | (C::X2 << 5) | C::X2);
		stops.push_back(c.jump_if_zero(C::X2, false, true).from);
	} else {
		c.copy(C::X1, C::X0);
		c.copy(C::X0, C::PP, true);
		c.call_to(reinterpret_cast<uintptr_t>(s.store ? &C82Pp::plain_store : &C82Pp::plain));
		stops.push_back(c.jump_if_zero(C::X0, true).from);
		c.move(s.reg, ~uint64_t{ 0 }, true);
	}
	c.jump_back(s.back);
}

} /* namespace odin */

#endif
