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

#include "odin/machine/boards/rollext/d3plus.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <thread>
#if defined(__AVX__) || defined(__SSE4_1__)
#include <immintrin.h>
#endif

#include "odin/common/repeats.hpp"
#include "odin/machine/core/state_file.hpp"
#include "odin/machine/core/worker.hpp"

namespace odin {

namespace {

/* The texture sheet: 2048 x 16384 texels */
constexpr uint32_t SHEET_W = 2048, SHEET_H = 16384;
/* The ROMs' bytes: 8 MB each, (y >> 1) * 1024 + (x >> 1) */
constexpr uint32_t ROM_SIZE = SHEET_W * SHEET_H / 4;
constexpr uint32_t BLACK = 0xFF000000u;
/* The palette: 32,768 big-endian words */
constexpr uint32_t PALETTE_BYTES = 0x10000;
/* The table: a bit per texel of the sheet's first 2048 rows */
constexpr uint32_t TABLE_BYTES = 2048 * SHEET_W / 8;
/* A depth that any pixel passes: the depth buffer as cleared */
constexpr double FAR = std::numeric_limits<double>::infinity();

/* The 8-bit level of a 5-bit one, as the reference renderer makes it
 * (c * 255 // 31). HEURISTIC: the DACs' own ramp is not known */
constexpr std::array<uint32_t, 32> LEVEL = [] {
	std::array<uint32_t, 32> level{};

	for (uint32_t c = 0; c < 32; c++)
		level[c] = c * 255 / 31;
	return level;
}();

/* HEURISTIC: a panel covers the points more than 1 % off its plane: HOW TO
 * PLAY's icon lies 0.25 % from its window (MEASURED), the 3D under a
 * RANKING's banner 2.9 % at least */
constexpr double PANEL_FAR = 1.01, PANEL_NEAR = 0.99;

/* A 9-bit coordinate of the setup packet */
constexpr int32_t
signed9(uint32_t field)
{
	return field & 256 ? static_cast<int32_t>(field) - 512 : static_cast<int32_t>(field);
}

/* whole() past 2^52: never taken by the game, kept out of the drawing's
 * loop */
[[gnu::noinline, gnu::cold]] int64_t
whole_far(double f)
{
	return static_cast<int64_t>(std::fmod(f, 16384.0));
}

/* floor(x), within a multiple of 16384 (the sheet wraps at 2048 and 16384):
 * exact for any finite x, as the reference renderer's integers are */
inline int64_t
whole(double x)
{
	const double f = std::floor(x);

	if (std::fabs(f) < 0x1p52) [[likely]]
		return static_cast<int64_t>(f);
	return whole_far(f);
}

/* Points of a line taken together, a double each: four with AVX, else two
 * (SSE2 has 16 registers of two doubles; ARM's NEON the same) */
#if defined(__AVX__)
constexpr int LANES = 4;
using Lanes = double __attribute__((vector_size(32)));
#else
constexpr int LANES = 2;
using Lanes = double __attribute__((vector_size(16)));
#endif

/* A double in every lane, as it is (-0.0 stays -0.0) */
inline Lanes
splat(double d)
{
	Lanes v;

	for (int k = 0; k < LANES; k++)
		v[k] = d;
	return v;
}

#if defined(__AVX__) || defined(__SSE4_1__)
/* The texels of the points, when floor(u) and floor(v) of all of them are
 * within 2^31 (then u and v are finite, and whole() of each is that floor
 * as a 32-bit integer, the texel its low bits plus the texture's origin, x
 * within the texture's repeat `wrap`): the x of each in tx, the y in ty.
 * Otherwise false: the caller takes them one by one */
inline bool
texels(const Lanes &u, const Lanes &v, uint32_t x0, uint32_t y0, uint32_t wrap, uint32_t *tx, uint32_t *ty)
{
#if defined(__AVX__)
	const __m256d fu = _mm256_round_pd(u, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
	const __m256d fv = _mm256_round_pd(v, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
	const __m256d sign = _mm256_set1_pd(-0.0), limit = _mm256_set1_pd(0x1p31);

	if (_mm256_movemask_pd(_mm256_and_pd(_mm256_cmp_pd(_mm256_andnot_pd(sign, fu), limit, _CMP_LT_OQ),
	                                     _mm256_cmp_pd(_mm256_andnot_pd(sign, fv), limit, _CMP_LT_OQ))) != 15)
		return false;
	_mm_storeu_si128(reinterpret_cast<__m128i *>(tx),
	                 _mm_or_si128(_mm_and_si128(_mm_add_epi32(_mm256_cvttpd_epi32(fu),
	                                                          _mm_set1_epi32(static_cast<int>(x0))),
	                                            _mm_set1_epi32(static_cast<int>(wrap))),
	                              _mm_set1_epi32(static_cast<int>(x0 & ~wrap))));
	_mm_storeu_si128(reinterpret_cast<__m128i *>(ty),
	                 _mm_and_si128(_mm_add_epi32(_mm256_cvttpd_epi32(fv), _mm_set1_epi32(static_cast<int>(y0))),
	                               _mm_set1_epi32(SHEET_H - 1)));
#else
	/* SSE4.1 (x86-64-v2) */
	const __m128d fu = _mm_round_pd(u, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
	const __m128d fv = _mm_round_pd(v, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC);
	const __m128d sign = _mm_set1_pd(-0.0), limit = _mm_set1_pd(0x1p31);

	/* cmplt: false for a NaN, as _CMP_LT_OQ */
	if (_mm_movemask_pd(_mm_and_pd(_mm_cmplt_pd(_mm_andnot_pd(sign, fu), limit),
	                               _mm_cmplt_pd(_mm_andnot_pd(sign, fv), limit))) != 3)
		return false;
	_mm_storel_epi64(reinterpret_cast<__m128i *>(tx),
	                 _mm_or_si128(_mm_and_si128(_mm_add_epi32(_mm_cvttpd_epi32(fu),
	                                                          _mm_set1_epi32(static_cast<int>(x0))),
	                                            _mm_set1_epi32(static_cast<int>(wrap))),
	                              _mm_set1_epi32(static_cast<int>(x0 & ~wrap))));
	_mm_storel_epi64(reinterpret_cast<__m128i *>(ty),
	                 _mm_and_si128(_mm_add_epi32(_mm_cvttpd_epi32(fv), _mm_set1_epi32(static_cast<int>(y0))),
	                               _mm_set1_epi32(SHEET_H - 1)));
#endif
	return true;
}
#endif

} /* namespace */

D3plus::D3plus()
	: m_sheet(size_t{ SHEET_W } * SHEET_H, 0), m_drawn(size_t{ WIDTH } * HEIGHT, BLACK),
	  m_shown(size_t{ WIDTH } * HEIGHT, BLACK), m_under(size_t{ WIDTH } * HEIGHT, BLACK),
	  m_depth(size_t{ WIDTH } * HEIGHT, FAR),
	  m_near_2d(size_t{ WIDTH } * HEIGHT, FAR),
	  m_helper(std::thread::hardware_concurrency() >= 4 ? std::make_unique<Worker>() : nullptr),
	  m_drawing(std::make_unique<Worker>())
{
	m_s.clip = { -256, 255, -192, 192 };
}

D3plus::~D3plus()
{
	settle();
	if (m_dump)
		std::fclose(m_dump);
}

void
D3plus::attach(const uint8_t *palette, const uint8_t *table)
{
	m_palette = palette;
	m_table = table;
	palette_written(0, PALETTE_BYTES);
}

void
D3plus::palette_written(uint32_t offset, uint32_t bytes)
{
	m_palette_changed = true;
	if (!m_palette)
		return;
	m_colours.resize(PALETTE_BYTES / 2);

	const uint32_t end = std::min(offset + bytes, PALETTE_BYTES);

	for (uint32_t entry = offset / 2; entry < (end + 1) / 2; entry++) {
		/* § 3, PROVEN: x RRRRR GGGGG BBBBB */
		const uint32_t colour = uint32_t{ m_palette[2 * entry] } << 8 | m_palette[2 * entry + 1];

		m_colours[entry] = BLACK | LEVEL[colour & 31] << 16 | LEVEL[colour >> 5 & 31] << 8 | LEVEL[colour >> 10 & 31];
	}
}

/* Texel (x, y): ic47 for x and y even, ic60 for x odd and y even, ic45 for
 * x even and y odd, ic58 for both odd (the sections
 * texture0-3 of odin-games.json in that order). A ROM missing reads 0 */
void
D3plus::set_textures(const std::array<std::vector<uint8_t>, 4> &roms)
{
	m_gpu_sheet.reset();
	for (uint32_t y = 0; y < SHEET_H; y++)
		for (uint32_t odd = 0; odd < 2; odd++) {
			const std::vector<uint8_t> &rom = roms[(y & 1) * 2 + odd];
			const size_t at = size_t{ y >> 1 } * (SHEET_W / 2);
			uint8_t *const row = &m_sheet[size_t{ y } * SHEET_W + odd];

			for (size_t x = 0; x < SHEET_W / 2; x++)
				row[2 * x] = at + x < std::min<size_t>(rom.size(), ROM_SIZE) ? rom[at + x] : 0;
		}
}

/* HEURISTIC: empty at power-up, the chip idle, both frames black, the
 * clipping rectangle the whole picture */
void
D3plus::reset()
{
	settle();
	m_s = State{};
	m_s.clip = { -256, 255, -192, 192 };
	m_polls = m_refused = 0;
	std::fill(m_drawn.begin(), m_drawn.end(), BLACK);
	std::fill(m_shown.begin(), m_shown.end(), BLACK);
	std::fill(m_depth.begin(), m_depth.end(), FAR);
	std::fill(m_near_2d.begin(), m_near_2d.end(), FAR);
	m_kept.clear();
	m_scene = {};
	m_last_scene.reset();
}

/* The chip takes the packet at the head of the FIFO once it is whole and
 * the previous one is done, draws it, then works PACKET_CYCLES on it.
 * Taking all of them at the end of a frame would not do: PP0 drops the
 * packets it has not sent when its task restarts (0x400001A0), and with ~30
 * a frame half of them would be lost. A marker is reached once the packets
 * before it are drawn. */
void
D3plus::take_due(uint64_t now)
{
	for (;;) {
		finish_pictures();
		if (m_s.count < PACKET || m_s.next_take > now)
			break;
		for (unsigned n = 0; n < PACKET; n++)
			m_s.current[n] = m_s.words[(m_s.head + n) % CAPACITY];
		m_s.head = (m_s.head + PACKET) % CAPACITY;
		m_s.count -= PACKET;
		m_s.taken++;
		m_s.next_take += PACKET_CYCLES;
		take(m_s.current);
	}
}

void
D3plus::finish_pictures()
{
	while (m_s.waiting_markers && m_s.marker_place[0] <= m_s.taken * PACKET) {
		next_picture();
		std::copy(m_s.marker_place.begin() + 1, m_s.marker_place.end(), m_s.marker_place.begin());
		std::copy(m_s.marker_frame.begin() + 1, m_s.marker_frame.end(), m_s.marker_frame.begin());
		m_s.waiting_markers--;
	}
}

/* HEURISTIC: the marker ends a picture;
 * the chip shows it and draws the next one into its other frame, black,
 * the depth buffer cleared. Two frames, as on the Gaelco 3D; what the
 * marker does on the board is not known */
void
D3plus::next_picture()
{
	if (m_gpu)
		end_scene();
	else
		queue(Job{ {}, {}, m_s.drawn_marker, m_s.drawn_frame, true });
	m_s.drawn_frame = m_s.marker_frame[0];
	m_s.drawn_marker = m_s.markers - m_s.waiting_markers + 1;
}

/* Both halves draw every packet, in order */
void
D3plus::draw_sent()
{
	for (size_t at = 0; at < m_sent.size();) {
		size_t end = at;

		while (end < m_sent.size() && !m_sent[end].end)
			end++;
		if (end > at)
			halves([this, at, end](const Rows &rows) {
				for (size_t i = at; i < end; i++)
					draw(m_sent[i].packet, m_sent[i].clip, Pass::IN_TURN, rows);
			});
		if (end < m_sent.size()) {
			halves([this](const Rows &rows) { end_rows(rows); });
			end_picture(m_sent[end].frame, m_sent[end].marker);
			end++;
		}
		at = end;
	}
}

template <typename Part>
void
D3plus::halves(const Part &part)
{
	if (!m_helper) {
		part(ALL);
		return;
	}
	m_helper->post([&part] { part(Rows{ HEIGHT / 2, HEIGHT, false }); });
	part(Rows{ 0, HEIGHT / 2, true });
	m_helper->wait();
}

void
D3plus::end_rows(const Rows &rows)
{
	const auto from = m_drawn.begin() + static_cast<std::ptrdiff_t>(size_t{ WIDTH } * rows.first);

	std::copy(from, from + static_cast<std::ptrdiff_t>(size_t{ WIDTH } * (rows.end - rows.first)),
	          m_under.begin() + static_cast<std::ptrdiff_t>(size_t{ WIDTH } * rows.first));
	for (const Kept &kept : m_kept)
		draw(kept.packet, kept.clip, Pass::LATE, rows);
	for (const Kept &kept : m_kept)
		draw(kept.packet, kept.clip, Pass::PANEL, rows);
}

void
D3plus::end_picture(uint32_t frame, uint64_t marker)
{
	m_kept.clear();
	if (!m_frames.empty()) {
		char path[1024];

		std::snprintf(path, sizeof(path), "%s-f%06u-m%06llu.ppm", m_frames.c_str(), frame,
		              static_cast<unsigned long long>(marker));
		if (std::FILE *const file = std::fopen(path, "wb")) {
			std::vector<uint8_t> rgb(size_t{ WIDTH } * HEIGHT * 3);

			for (size_t i = 0; i < m_drawn.size(); i++)
				for (unsigned c = 0; c < 3; c++)
					rgb[3 * i + c] = static_cast<uint8_t>(m_drawn[i] >> (8 * c));
			std::fprintf(file, "P6\n%u %u\n255\n", WIDTH, HEIGHT);
			std::fwrite(rgb.data(), 1, rgb.size(), file);
			std::fclose(file);
		}
	}
	std::swap(m_drawn, m_shown);
	std::fill(m_drawn.begin(), m_drawn.end(), BLACK);
	std::fill(m_depth.begin(), m_depth.end(), FAR);
	std::fill(m_near_2d.begin(), m_near_2d.end(), FAR);
}

/* The setup packet sets the clipping rectangle at once; the others are
 * drawn with the rectangle in force when they are taken */
void
D3plus::take(const std::array<uint64_t, PACKET> &packet)
{
	const uint32_t w0 = static_cast<uint32_t>(packet[0] >> 32), w1 = static_cast<uint32_t>(packet[0]),
	               w3 = static_cast<uint32_t>(packet[1]);

	if (w0 >> 30 == 2) {
		/* w1 and w3 the clipping rectangle (PROVEN); HEURISTIC, its
		 * edges included */
		m_s.clip = { signed9(w1 >> 23 & 511), signed9(w1 >> 11 & 511), signed9(w3 >> 11 & 511),
		             signed9(w3 >> 23 & 511) };
		return;
	}
	if (m_gpu) {
		scene_packet(packet);
		return;
	}
	m_queued.emplace_back(packet, m_s.clip, 0, 0, false);
	queued();
}

void
D3plus::queue(const Job &job)
{
	m_queued.push_back(job);
	m_end_queued |= job.end;
	queued();
}

void
D3plus::queued()
{
	if (m_queued.size() >= BATCH || ((m_queued.size() >= SOME || m_end_queued) && m_drawing->idle()))
		send();
}

void
D3plus::send()
{
	if (m_queued.empty())
		return;
	m_drawing->wait();
	std::swap(m_queued, m_sent);
	m_queued.clear();
	m_end_sent = m_end_queued;
	m_end_queued = false;
	m_drawing->post([this] { draw_sent(); });
}

void
D3plus::settle()
{
	send();
	m_drawing->wait();
	m_end_sent = false;
}

/* The picture shown is read once the frame is run: the ends of pictures
 * sent are drawn first. The packets queued after the last end are only
 * drawn into the next picture's buffers, which nothing reads before the
 * next settle */
void
D3plus::finished()
{
	if (m_end_queued)
		send();
	if (m_end_sent) {
		m_drawing->wait();
		m_end_sent = false;
	}
}

/* A packet: w0 bits 31-30 the type (10 setup, 01 and 00
 * a triangle, 11 a quad), vertices (w1, w3), (w5, w7), (w9, w11), (w13,
 * w15), (w17, w19) as floats in the picture's coordinates; planes U = w6 x +
 * w8 y + w18, V = w14 x + w16 y + w22, Q = w10 x + w12 y + w20; w2 >> 8 the
 * texture's address, w4 its depth */
void
D3plus::draw(const std::array<uint64_t, PACKET> &packet, const std::array<int32_t, 4> &clip, Pass pass,
             const Rows &rows)
{
	const auto word = [&packet](unsigned i) {
		return static_cast<uint32_t>(i & 1 ? packet[i / 2] : packet[i / 2] >> 32);
	};
	const auto real = [&word](unsigned i) { return static_cast<double>(std::bit_cast<float>(word(i))); };
	const uint32_t w0 = word(0);
	const unsigned type = w0 >> 30;

	if (!m_palette || !m_table)
		return;

	/* HEURISTIC: type 00 (never seen) drawn as a triangle like 01 */
	const unsigned corners = type == 3 ? 4 : 3;
	std::array<double, 4> vx{}, vy{};

	for (unsigned k = 0; k < corners; k++) {
		vx[k] = real(1 + 4 * k);
		vy[k] = real(3 + 4 * k);
	}

	const double ua = real(6), ub = real(8), uc = real(18);
	const double va = real(14), vb = real(16), vc = real(22);
	const double qa = real(10), qb = real(12), qc = real(20);
	/* § 5, PROVEN: z = (w4 >> 7) / Q, w4 unsigned (the far backdrop has
	 * bit 31 set); the nearer wins, DEDUCED: the later on a tie */
	const double depth = static_cast<double>(word(4) >> 7);
	/* HEURISTIC: the depth's Q without the lowest bit of its three floats.
	 * KONKRET's name on the READY screen (Q 355) and the tile before it
	 * (Q 355.0000305, that bit above: the game's rounding) are level on the
	 * cabinet, which shows the name whole */
	const bool odd = ((word(10) | word(12) | word(20)) & 1) != 0;
	const auto even = [&word](unsigned i) { return static_cast<double>(std::bit_cast<float>(word(i) & ~1u)); };
	/* § 2, PROVEN: X0 = A & 0x7FF, Y0 = A >> 11, + 8192 with bit 24 of w0 */
	const uint32_t address = word(2) >> 8;
	const int64_t x0 = address & 0x7FF, y0 = (address >> 11) + (w0 >> 24 & 1 ? 8192 : 0);
	/* DEDUCED: x repeats within the block of 16 << bits 28-26 of w0
	 * texels that holds X0 (111, 2048: the sheet's width; 010, 64: the
	 * railway's tile, its rails repeated on the cabinet). UNKNOWN: y, on
	 * the sheet (textures of 111 lie across rows 2048 apart) */
	const uint32_t wrap = (16u << (w0 >> 26 & 7)) - 1u, xbase = static_cast<uint32_t>(x0) & ~wrap;
	/* § 3, PROVEN: the bank in bits 14-8 of w0. UNKNOWN: bit 15 of the
	 * colours, ignored */
	const uint32_t bank = (w0 >> 8 & 0x7F) << 8;
	/* § 7, HEURISTIC: bits 23-20 of w0 an opacity L (0: opaque); the
	 * pixel becomes dst + (src - dst) * L / 16, its depth not written; at
	 * the picture's end L counts half (L 14: 7/16, the shadows MEASURED on
	 * cabinet videos), on a panel 10/14 (10/16, the banners to Reda's eye) */
	const int level = static_cast<int>(w0 >> 20 & 15);
	const bool late = pass != Pass::IN_TURN, panel = pass == Pass::PANEL;
	/* DEDUCED: bit 29 of w0 skips the depth test. The road's name after
	 * CHOOSE A ROAD has it and lies behind the full-screen backdrop, yet
	 * the cabinet shows it in front. HEURISTIC: its depth is written where
	 * it is nearer, as the test would: the control screen's "up right"
	 * needs it written, and written everywhere, the board would show
	 * through the flames of its wheels */
	const bool tested = !(w0 >> 29 & 1);
	const auto [xmin, xmax, ymin, ymax] = clip;

	/* HEURISTIC: a translucent packet with the depth test is drawn at the
	 * picture's end in the order taken, the flat ones (panels: Q the same
	 * everywhere) last. The cabinet shows the 3D through the RANKING's
	 * banners, which the game sends first; it sorts nothing (0x40001560).
	 * Not a panel, it mixes with the picture as it was before them, the
	 * last one winning: on the cabinet a shadow over a shadow is no darker
	 * (DEDUCED: the chip never reads its picture back) */
	if (!late && level && tested) {
		if (rows.keeps)
			m_kept.push_back({ packet, clip });
		return;
	}
	if (late && (qa == 0.0 && qb == 0.0) != panel)
		return;

	double top = vy[0], bottom = vy[0];

	for (unsigned k = 1; k < corners; k++) {
		if (vy[k] > top)
			top = vy[k];
		if (vy[k] < bottom)
			bottom = vy[k];
	}

	/* The edges that are not level, in order, their differences taken
	 * once: the same doubles as taken on each line */
	struct Edge {
		double ax, ay, dx, dy, low, high;
	};
	std::array<Edge, 4> edges{};
	unsigned sides = 0;

	for (unsigned k = 0; k < corners; k++) {
		const double ax = vx[k], ay = vy[k], bx = vx[(k + 1) % corners], by = vy[(k + 1) % corners];

		if (ay == by)
			continue;
		edges[sides++] = { ax, ay, bx - ax, by - ay, ay < by ? ay : by, ay < by ? by : ay };
	}

	/* The lines the tests below can let through: in the rectangle and
	 * the picture, at or under top and at or over bottom (no bound from
	 * a NaN, which fails no test) */
	int high = std::min({ ymax, 192, 192 - rows.first }), low = std::max({ ymin, -191, 193 - rows.end });

	if (top < 192.0)
		high = top >= -191.0 ? std::min(high, static_cast<int>(std::floor(top))) : -192;
	if (bottom > -191.0)
		low = bottom <= 192.0 ? std::max(low, static_cast<int>(std::ceil(bottom))) : 193;

	/* The buffers, in locals: the stores of points do not reload them */
	double *const depths = m_depth.data(), *const near_2d = m_near_2d.data();
	uint32_t *const drawn = m_drawn.data();
	const uint32_t *const under = m_under.data();
	const uint8_t *const sheet = m_sheet.data(), *const table = m_table;
	const uint32_t *const colours = m_colours.data();

	const Lanes qa_ = splat(qa), ua_ = splat(ua), va_ = splat(va), qc_ = splat(qc), uc_ = splat(uc), vc_ = splat(vc);
	const Lanes depth_ = splat(depth), step = splat(LANES);
	const Lanes za_ = splat(even(10)), zc_ = splat(even(20));

	for (int sy = high; sy >= low; sy--) {
		/* § 6: the pixel's sample point at whole coordinates (DEDUCED) */
		const int py = 192 - sy;
		const double y = sy;

		if (sy > ymax || sy < ymin || y > top || y < bottom)
			continue;

		/* HEURISTIC (§ 6): the edges crossing the line, a line from an
		 * edge's lower end included, its upper end not */
		double left = 0.0, right = 0.0;
		unsigned crossed = 0;

		for (unsigned k = 0; k < sides; k++) {
			const Edge &e = edges[k];

			if (!(e.low <= y && y < e.high))
				continue;

			const double x = e.ax + (y - e.ay) * e.dx / e.dy;

			if (crossed == 0) {
				left = right = x;
			} else {
				if (x < left)
					left = x;
				if (x > right)
					right = x;
			}
			crossed++;
		}
		if (crossed < 2 || !std::isfinite(left) || !std::isfinite(right))
			continue;

		/* HEURISTIC (§ 6): pixels ceil(left) to ceil(right) - 1, within
		 * the clipping rectangle */
		const double from = std::max(std::ceil(left), static_cast<double>(xmin));
		const double to = std::min(std::ceil(right) - 1.0, static_cast<double>(xmax));

		if (from > to)
			continue;

		/* Within the rectangle, so within the picture (x -256 to 255) */
		const int first = std::max(static_cast<int>(from), -256), last = std::min(static_cast<int>(to), 255);
		const double qrow = qb * y, urow = ub * y, vrow = vb * y;
		const Lanes qrow_ = splat(qrow), urow_ = splat(urow), vrow_ = splat(vrow);
		const size_t row = static_cast<size_t>(py) * WIDTH + 256;
		/* A point that passed the depth test (or skips it), u and v
		 * finite, at its texel */
		const auto put = [&](size_t i, uint32_t tx, uint32_t ty, double z) {
			/* § 4, PROVEN: the table's bit of the texel, rows below
			 * 2048 only; 1, not written (the game's copy has its bytes
			 * swapped in pairs, 0x400403E0) */
			if (ty < 2048 && (table[(ty * 256 + (tx >> 3)) ^ 1] >> (tx & 7) & 1))
				return;

			const uint32_t colour = colours[bank + sheet[size_t{ ty } * SHEET_W + tx]];

			if (level) {
				const uint32_t old = pass == Pass::LATE ? under[i] : drawn[i];
				const int r0 = static_cast<int>(old & 0xFF), g0 = static_cast<int>(old >> 8 & 0xFF),
				          b0 = static_cast<int>(old >> 16 & 0xFF);
				const int r = static_cast<int>(colour & 0xFF), g = static_cast<int>(colour >> 8 & 0xFF),
				          b = static_cast<int>(colour >> 16 & 0xFF);

				/* Rounded down, as the reference renderer does */
				const auto mix = [pass, level](int c0, int c) {
					const int n = (c - c0) * level;

					return static_cast<uint32_t>(c0 + (pass == Pass::LATE    ? n >> 5
					                                   : pass == Pass::PANEL ? (n * 5 - (n < 0 ? 111 : 0)) / 112
					                                                         : n >> 4));
				};

				drawn[i] = BLACK | mix(b0, b) << 16 | mix(g0, g) << 8 | mix(r0, r);
			} else {
				if (!(z > depths[i]))
					depths[i] = z;
				if (!tested && z < near_2d[i])
					near_2d[i] = z;
				drawn[i] = colour;
			}
		};
		/* The depth test; a panel's: under the nearer opaque points with
		 * bit 29 (its words), off its plane */
		const auto shown = [&](size_t i, double z) {
			if (panel)
				return !(z > near_2d[i]) && (depths[i] > z * PANEL_FAR || depths[i] < z * PANEL_NEAR);
			return !(tested && z > depths[i]);
		};

		/* LANES points at a time: each lane the same operations, in
		 * the same order, as for one point (the divisions too, rounded
		 * alike); the lanes past the span are left unused. x stays
		 * whole, so adding LANES is exact */
		Lanes x;

		for (int k = 0; k < LANES; k++)
			x[k] = static_cast<double>(first + k);
		for (int sx = first; sx <= last; sx += LANES, x += step) {
			const Lanes q = qa_ * x + qrow_ + qc_;
			const Lanes z = odd ? depth_ / (za_ * x + splat(even(12) * y) + zc_) : depth_ / q;
			const Lanes u = (ua_ * x + urow_ + uc_) / q, v = (va_ * x + vrow_ + vc_) / q;
			const int lanes = std::min(LANES, last - sx + 1);
			const size_t at = row + static_cast<size_t>(sx);

#if defined(__AVX__) || defined(__SSE4_1__)
			uint32_t txs[LANES], tys[LANES];

			if (texels(u, v, static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), wrap, txs, tys)) {
				for (int k = 0; k < lanes; k++)
					if (q[k] != 0.0 && shown(at + k, z[k]))
						put(at + k, txs[k], tys[k], z[k]);
				continue;
			}
#endif
			for (int k = 0; k < lanes; k++) {
				if (q[k] == 0.0)
					continue;

				const size_t i = at + static_cast<size_t>(k);

				if (!shown(i, z[k]))
					continue;
				if (!std::isfinite(u[k]) || !std::isfinite(v[k]))
					continue;

				/* § 2: texel floor(u), floor(v) from the texture's
				 * origin (HEURISTIC: floor), x within its repeat */
				put(i, (static_cast<uint32_t>(x0 + whole(u[k])) & wrap) | xbase,
				    static_cast<uint32_t>(y0 + whole(v[k])) & (SHEET_H - 1), z[k]);
			}
		}
	}
}

void
D3plus::set_gpu(bool on, bool native)
{
	/* At 1x, Native changes nothing */
	if (on == m_gpu && (native == m_native || !on))
		return;
	settle();
	if (on && !m_gpu_sheet)
		/* The same bytes: two rows of 2048 texels make a row of 4096 */
		m_gpu_sheet = std::make_shared<std::vector<uint8_t>>(m_sheet);
	if (on != m_gpu) {
		m_scene = {};
		m_last_scene.reset();
		m_kept.clear();
	}
	m_gpu = on;
	m_native = native;
}

std::shared_ptr<const D3plusScene>
D3plus::scene()
{
	if (!m_last_scene) {
		auto blank = std::make_shared<D3plusScene>();

		blank->sheet = m_gpu_sheet;
		blank->table = gpu_table();
		blank->palettes.push_back(gpu_palette());
		m_last_scene = std::move(blank);
	}
	return m_last_scene;
}

/* The palette's words as they are now, made again once it has changed */
std::shared_ptr<const std::vector<uint16_t>>
D3plus::gpu_palette()
{
	if (m_palette_changed || !m_gpu_palette) {
		auto words = std::make_shared<std::vector<uint16_t>>(PALETTE_BYTES / 2, 0);

		if (m_palette)
			for (size_t e = 0; e < words->size(); e++)
				(*words)[e] = static_cast<uint16_t>(m_palette[2 * e] << 8 | m_palette[2 * e + 1]);
		m_gpu_palette = std::move(words);
		m_palette_changed = false;
	}
	return m_gpu_palette;
}

std::shared_ptr<const std::vector<uint8_t>>
D3plus::gpu_table()
{
	if (m_table_changed || !m_gpu_table) {
		m_gpu_table = m_table ? std::make_shared<std::vector<uint8_t>>(m_table, m_table + TABLE_BYTES)
		                      : std::make_shared<std::vector<uint8_t>>(TABLE_BYTES, 0);
		m_table_changed = false;
	}
	return m_gpu_table;
}

/* The scene of a picture, finished at its marker as the frame drawn at 1x
 * is (next_picture). MEASURED: the table is never
 * written between two packets of a picture: one table a picture */
void
D3plus::end_scene()
{
	/* As at 1x (end_picture): the translucent packets with the depth test
	 * last, the last first (a point takes the first, the stencil), then the
	 * panels; the panels again, nearer (NEARER); the opaque packets with
	 * bit 29 again, over them */
	std::vector<D3plusRun> &runs = m_scene.runs;
	const auto late = std::stable_partition(runs.begin(), runs.end(),
	                                        [](const D3plusRun &run) { return !(run.translucent && run.tested); });
	const auto panels = std::stable_partition(
		late, runs.end(), [](const D3plusRun &run) { return run.kind == D3plusRun::Kind::PACKETS; });
	std::reverse(late, panels);
	const size_t in_turn = static_cast<size_t>(late - runs.begin());
	const uint32_t nearer = static_cast<uint32_t>(m_scene.vertices.size());

	for (auto run = panels; run != runs.end(); run++)
		for (uint32_t i = run->first; i < run->first + run->count; i++) {
			D3plusVertex corner = m_scene.vertices[i];

			corner.mode ^= D3plusVertex::FARTHER | D3plusVertex::NEARER;
			m_scene.vertices.push_back(corner);
		}
	if (m_scene.vertices.size() > nearer) {
		runs.push_back({ nearer, static_cast<uint32_t>(m_scene.vertices.size()) - nearer, true, true,
		                 D3plusRun::Kind::PANEL_NEAR });
		for (size_t r = 0; r < in_turn; r++)
			if (!runs[r].translucent && !runs[r].tested)
				runs.push_back({ runs[r].first, runs[r].count, false, false, D3plusRun::Kind::OVER_PANELS });
	}

	auto scene = std::make_shared<D3plusScene>(std::move(m_scene));

	m_scene = {};
	m_scene.vertices.reserve(scene->vertices.size());
	if (scene->palettes.empty())
		scene->palettes.push_back(gpu_palette());
	scene->sheet = m_gpu_sheet;
	scene->table = gpu_table();
	m_last_scene = std::move(scene);
}

/* The clip rectangle of a scene: that of the whole screen reaches the sides
 * of a wide picture (set_wide), which its 9-bit fields cannot say */
std::array<int32_t, 4>
D3plus::scene_clip() const
{
	std::array<int32_t, 4> clip = m_s.clip;

	if (clip[0] <= -256 && clip[1] >= 255) {
		clip[0] = -256 - m_wide;
		clip[1] = 255 + m_wide;
	}
	return clip;
}

/* A packet into the scene, with what draw() reads of it (same words, same
 * fields); the GPU works its points out (d3plus_draw.frag). A quad is two
 * triangles, 0 1 2 and 0 2 3: MEASURED, they hold every
 * point of the board's outline. Native 2D: a flat packet becomes the points
 * of the board draw() would cover, worked out by its own rule */
void
D3plus::scene_packet(const std::array<uint64_t, PACKET> &packet)
{
	const auto word = [&packet](unsigned i) {
		return static_cast<uint32_t>(i & 1 ? packet[i / 2] : packet[i / 2] >> 32);
	};
	const auto real = [&word](unsigned i) { return std::bit_cast<float>(word(i)); };
	const uint32_t w0 = word(0);

	if (!m_palette || !m_table)
		return;

	/* The palette as the chip takes the packet: a new piece of the picture
	 * once it was written after the picture's first packet (MEASURED: only
	 * at power-up, 3 pieces at most) */
	if (m_palette_changed || m_scene.palettes.empty()) {
		std::shared_ptr<const std::vector<uint16_t>> now = gpu_palette();

		if (m_scene.vertices.empty())
			m_scene.palettes.assign(1, std::move(now));
		else if (m_scene.palettes.size() < D3plusScene::PALETTES)
			m_scene.palettes.push_back(std::move(now));
		else
			/* Never seen: the last piece takes the last palette */
			m_scene.palettes.back() = std::move(now);
	}

	const unsigned corners = w0 >> 30 == 3 ? 4 : 3;
	const uint32_t address = word(2) >> 8;
	const uint32_t x0 = address & 0x7FF, y0 = (address >> 11) + (w0 >> 24 & 1 ? 8192 : 0);
	const uint32_t level = w0 >> 20 & 15;
	D3plusVertex corner{};

	corner.q[0] = real(10);
	corner.q[1] = real(12);
	corner.q[2] = real(20);
	corner.depth = static_cast<float>(word(4) >> 7);
	corner.u[0] = real(6);
	corner.u[1] = real(8);
	corner.u[2] = real(18);
	corner.v[0] = real(14);
	corner.v[1] = real(16);
	corner.v[2] = real(22);
	corner.texture = x0 | y0 << 11;
	corner.mode = (w0 >> 8 & 0x7F) | level << 8 | static_cast<uint32_t>(m_scene.palettes.size() - 1) << 12 |
	              (w0 >> 26 & 7) << 20;
	const std::array<int32_t, 4> clip = scene_clip();

	for (unsigned k = 0; k < 4; k++)
		corner.rect[k] = static_cast<int16_t>(clip[k]);

	const size_t first = m_scene.vertices.size();
	const auto put = [&](double x, double y) {
		corner.x = static_cast<float>(x);
		corner.y = static_cast<float>(y);
		m_scene.vertices.push_back(corner);
	};
	std::array<double, 4> vx{}, vy{};

	for (unsigned k = 0; k < corners; k++) {
		vx[k] = real(1 + 4 * k);
		vy[k] = real(3 + 4 * k);
	}
	if (!m_native || corner.q[0] != 0.0f || corner.q[1] != 0.0f) {
		for (const unsigned k : { 0u, 1u, 2u })
			put(vx[k], vy[k]);
		if (corners == 4)
			for (const unsigned k : { 0u, 2u, 3u })
				put(vx[k], vy[k]);
	} else {
		/* The lines and points draw() covers: its rule and its
		 * arithmetic, line by line; lines of the same points make one
		 * rectangle of the board's points */
		const auto [xmin, xmax, ymin, ymax] = clip;
		double top = vy[0], bottom = vy[0];

		for (unsigned k = 1; k < corners; k++) {
			if (vy[k] > top)
				top = vy[k];
			if (vy[k] < bottom)
				bottom = vy[k];
		}

		struct Edge {
			double ax, ay, dx, dy, low, high;
		};
		std::array<Edge, 4> edges{};
		unsigned sides = 0;

		for (unsigned k = 0; k < corners; k++) {
			const double ax = vx[k], ay = vy[k], bx = vx[(k + 1) % corners], by = vy[(k + 1) % corners];

			if (ay == by)
				continue;
			edges[sides++] = { ax, ay, bx - ax, by - ay, ay < by ? ay : by, ay < by ? by : ay };
		}

		int high = std::min(ymax, 192), low = std::max(ymin, -191);

		if (top < 192.0)
			high = top >= -191.0 ? std::min(high, static_cast<int>(std::floor(top))) : -192;
		if (bottom > -191.0)
			low = bottom <= 192.0 ? std::max(low, static_cast<int>(std::ceil(bottom))) : 193;

		int kept_first = 0, kept_last = -1, kept_top = 0, kept_bottom = 0;
		const auto flush = [&] {
			if (kept_first > kept_last)
				return;
			corner.mode |= D3plusVertex::NATIVE;
			corner.rect[0] = static_cast<int16_t>(kept_first);
			corner.rect[1] = static_cast<int16_t>(kept_last);
			corner.rect[2] = static_cast<int16_t>(kept_bottom);
			corner.rect[3] = static_cast<int16_t>(kept_top);

			const double l = kept_first - 0.5, r = kept_last + 0.5, t = kept_top + 0.5, b = kept_bottom - 0.5;

			put(l, t);
			put(r, t);
			put(r, b);
			put(l, t);
			put(r, b);
			put(l, b);
			kept_last = kept_first - 1;
		};

		for (int sy = high; sy >= low; sy--) {
			const double y = sy;

			if (sy > ymax || sy < ymin || y > top || y < bottom) {
				flush();
				continue;
			}

			double left = 0.0, right = 0.0;
			unsigned crossed = 0;

			for (unsigned k = 0; k < sides; k++) {
				const Edge &e = edges[k];

				if (!(e.low <= y && y < e.high))
					continue;

				const double x = e.ax + (y - e.ay) * e.dx / e.dy;

				if (crossed == 0) {
					left = right = x;
				} else {
					if (x < left)
						left = x;
					if (x > right)
						right = x;
				}
				crossed++;
			}

			const double from = std::max(std::ceil(left), static_cast<double>(xmin));
			const double to = std::min(std::ceil(right) - 1.0, static_cast<double>(xmax));

			if (crossed < 2 || !std::isfinite(left) || !std::isfinite(right) || from > to) {
				flush();
				continue;
			}

			const int from_x = std::max(static_cast<int>(from), -256 - m_wide);
			const int to_x = std::min(static_cast<int>(to), 255 + m_wide);

			if (kept_first <= kept_last && from_x == kept_first && to_x == kept_last) {
				kept_bottom = sy;
				continue;
			}
			flush();
			kept_first = from_x;
			kept_last = to_x;
			kept_top = kept_bottom = sy;
		}
		flush();
	}

	const uint32_t added = static_cast<uint32_t>(m_scene.vertices.size() - first);

	if (!added)
		return;

	const bool translucent = level != 0, tested = !(w0 >> 29 & 1);
	/* As at 1x (draw): drawn at the picture's end (end_scene) */
	const bool panel = translucent && tested && real(10) == 0.0f && real(12) == 0.0f;
	const D3plusRun::Kind kind = panel ? D3plusRun::Kind::PANEL_FAR : D3plusRun::Kind::PACKETS;

	if (translucent && tested)
		for (size_t i = first; i < m_scene.vertices.size(); i++)
			m_scene.vertices[i].mode |= D3plusVertex::LATE | (panel ? D3plusVertex::FARTHER : 0);
	/* A run each, those drawn last first */
	if (!(translucent && tested && !panel) && !m_scene.runs.empty()) {
		D3plusRun &last = m_scene.runs.back();

		if (last.translucent == translucent && last.tested == tested && last.kind == kind &&
		    last.first + last.count == first) {
			last.count += added;
			return;
		}
	}
	m_scene.runs.push_back({ static_cast<uint32_t>(first), added, translucent, tested, kind });
}

void
D3plus::receive(uint64_t word, uint32_t addr, uint64_t now)
{
	update(now);
	/* A packet that ends now cannot be taken before now */
	if (m_s.count < PACKET)
		m_s.next_take = std::max(m_s.next_take, now);
	if (m_s.count >= DEPTH)
		/* HEURISTIC: kept; the board would make the TC wait (SPRU261
		 * § 8.3.4), which is not emulated */
		repeats::print(stderr, "d3plus: a transfer into the full FIFO\n");
	if (m_s.count < CAPACITY) {
		m_s.words[(m_s.head + m_s.count) % CAPACITY] = word;
		m_s.count++;
	} else {
		repeats::print(stderr, "d3plus: FIFO overflow, a doubleword lost\n");
	}
	if (m_dump) {
		const unsigned n = static_cast<unsigned>(m_s.received % PACKET);

		if (n == 0)
			m_line_addr = addr;
		m_line[n] = word;
		if (n == PACKET - 1) {
			std::fprintf(m_dump, "P %llu %08X", static_cast<unsigned long long>(now), m_line_addr);
			for (const uint64_t w : m_line)
				std::fprintf(m_dump, " %08X %08X", static_cast<unsigned>(w >> 32), static_cast<unsigned>(w));
			std::fputc('\n', m_dump);
		}
	}
	m_s.received++;
}

/* Kept at its place in the stream, and HEURISTIC, takes no room in the
 * FIFO: the chip reaches it once it has drawn the packets before it */
void
D3plus::marker(uint64_t now)
{
	update(now);
	m_s.markers++;
	m_s.marker_at = m_s.received;
	if (m_dump)
		std::fprintf(m_dump, "M %llu %llu\n", static_cast<unsigned long long>(now),
		             static_cast<unsigned long long>(m_s.received));
	if (m_s.waiting_markers == MARKERS) {
		/* Never seen: the chip would be 16 pictures behind */
		repeats::print(stderr, "d3plus: too many markers waiting, a picture ended early\n");
		m_s.marker_place[0] = 0;
		finish_pictures();
	}
	m_s.marker_place[m_s.waiting_markers] = m_s.received;
	m_s.marker_frame[m_s.waiting_markers] = m_frame;
	m_s.waiting_markers++;
	finish_pictures();
}

void
D3plus::polled(uint64_t now, bool room, uint64_t count)
{
	update(now);
	if ((m_s.count + BURST <= DEPTH) != room)
		/* Never: the last poll would have answered otherwise */
		repeats::print(stderr, "d3plus: polls counted ahead answer otherwise\n");
	m_polls += count;
	m_refused += room ? 0 : count;
}

bool
D3plus::open_dump(const std::string &path)
{
	if (m_dump)
		std::fclose(m_dump);
	m_dump = std::fopen(path.c_str(), "w");
	if (!m_dump)
		std::fprintf(stderr, "ERROR: d3plus: cannot write '%s'\n", path.c_str());
	return m_dump != nullptr;
}

void
D3plus::frame_start(unsigned frame)
{
	m_frame = frame;
	if (m_dump)
		std::fprintf(m_dump, "F %u %llu %llu\n", frame, static_cast<unsigned long long>(m_polls),
		             static_cast<unsigned long long>(m_refused));
}

bool
D3plus::save_buffers(StateFile &state)
{
	settle();

	const uint32_t kept = static_cast<uint32_t>(m_kept.size());

	return state.put(m_drawn.data(), static_cast<uint32_t>(m_drawn.size() * sizeof(m_drawn[0]))) &&
	       state.put(m_shown.data(), static_cast<uint32_t>(m_shown.size() * sizeof(m_shown[0]))) &&
	       state.put(m_depth.data(), static_cast<uint32_t>(m_depth.size() * sizeof(m_depth[0]))) &&
	       state.put(m_near_2d.data(), static_cast<uint32_t>(m_near_2d.size() * sizeof(m_near_2d[0]))) &&
	       state.put(kept) && state.put(m_kept.data(), static_cast<uint32_t>(kept * sizeof(Kept)));
}

bool
D3plus::load_buffers(StateFile &state)
{
	settle();

	uint32_t kept = 0;
	const bool ok = state.get(m_drawn.data(), static_cast<uint32_t>(m_drawn.size() * sizeof(m_drawn[0]))) &&
	                state.get(m_shown.data(), static_cast<uint32_t>(m_shown.size() * sizeof(m_shown[0]))) &&
	                state.get(m_depth.data(), static_cast<uint32_t>(m_depth.size() * sizeof(m_depth[0]))) &&
	                state.get(m_near_2d.data(), static_cast<uint32_t>(m_near_2d.size() * sizeof(m_near_2d[0]))) &&
	                state.get(kept) && kept <= MAX_KEPT;

	if (ok)
		m_kept.resize(kept);
	return ok && state.get(m_kept.data(), static_cast<uint32_t>(kept * sizeof(Kept)));
}

} /* namespace odin */
