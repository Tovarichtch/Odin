/*
 *  ██████╗ ██████╗ ██╗███╗   ██╗
 * ██╔═══██╗██╔══██╗██║████╗  ██║
 * ██║   ██║██║  ██║██║██╔██╗ ██║
 * ██║   ██║██║  ██║██║██║╚██╗██║
 * ╚██████╔╝██████╔╝██║██║ ╚████║
 *  ╚═════╝ ╚═════╝ ╚═╝╚═╝  ╚═══╝
 *
 * Copyright (C) 2026 Réda Chérif-Touil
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

#include "odin/host/gfx/vk_diag.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#if defined(_WIN32)
#include <windows.h>
#include <dbghelp.h>
#else
#include <dlfcn.h>
#include <sys/utsname.h>
#endif

#include "odin/common/env.hpp"

#if !defined(_WIN32)
extern char **environ;
#endif

namespace odin::vk::diag {

namespace {

using Clock = std::chrono::steady_clock;

/* Steps kept (two words each on the card: begun, ended) and frames kept */
constexpr uint32_t SLOTS = 8192;
constexpr uint32_t KEPT = 120;
/* A wait for the card this long is told at once */
constexpr double SLOW_MS = 200.0;

enum Kind : uint8_t { PASS, CLEAR, CLEAR_DEPTH, BLIT, COPY_IMAGE, BUFFER_TO_IMAGE, IMAGE_TO_BUFFER, COPY_BUFFER, FILL };
const char *const KIND_NAMES[] = { "pass",           "clear",           "clear depth", "blit", "copy image",
	                           "buffer to image", "image to buffer", "copy buffer", "fill buffer" };

struct Step {
	uint32_t seq = 0;
	uint32_t sending = 0;	/* the sending it was written for */
	Kind kind = PASS;
	uint32_t w = 0, h = 0;
	int32_t format = 0;
	bool depth = false;
	uint64_t bytes = 0;
	const void *caller = nullptr;
};

struct Sending {
	uint32_t number = 0;
	double at_ms = 0.0, waited_ms = 0.0, acquire_ms = 0.0;
	uint32_t first = 0, last = 0;	/* its steps */
	uint32_t pipelines = 0;
	int acquired = 1, presented = 1;	/* VkResult; 1: none */
	uint32_t image = 0;
	struct {
		const char *what;
		uint64_t value;
	} notes[4]{};
	unsigned noted = 0;
};

struct ImageInfo {
	uint32_t w, h;
	int32_t format;
};

struct State {
	bool on = false, zero = false, serial = false, no_cache = false;
	int test_lost = 0;
	Functions real;	/* the calls before being watched */
	VkInstance instance = VK_NULL_HANDLE;
	VkPhysicalDevice gpu = VK_NULL_HANDLE;
	VkDevice device = VK_NULL_HANDLE;
	VkPhysicalDeviceMemoryProperties memory{};
	bool want_marker = false, want_fault = false, want_budget = false;
	PFN_vkCmdWriteBufferMarkerAMD mark = nullptr;
	PFN_vkGetDeviceFaultInfoEXT fault = nullptr;
	PFN_vkGetPhysicalDeviceMemoryProperties2 memory2 = nullptr;
	VkPhysicalDeviceFaultFeaturesEXT fault_features{};
	VkBuffer marks = VK_NULL_HANDLE;
	VkDeviceMemory marks_memory = VK_NULL_HANDLE;
	volatile uint32_t *slots = nullptr;

	std::recursive_mutex lock;
	uint32_t seq = 0, sendings = 0;
	std::array<Step, SLOTS> steps{};
	std::array<Sending, KEPT> frames{};
	Sending current;
	std::unordered_map<VkCommandBuffer, uint32_t> open;	/* the pass begun in each */
	std::unordered_map<VkImage, ImageInfo> images;
	std::unordered_map<VkImageView, VkImage> views;
	std::unordered_map<VkDeviceMemory, std::pair<VkDeviceSize, uint32_t>> allocations;
	VkDeviceSize allocated[VK_MAX_MEMORY_TYPES]{};
	std::thread::id thread;
	bool thread_set = false, other_thread_told = false;
	unsigned slow_told = 0, failures_told = 0, pipelines_told = 0;
	Clock::time_point start = Clock::now();
	std::atomic<bool> reporting{ false };
	std::string folder;	/* of the program: the files of a crash */
};

State &
state()
{
	static State s;
	return s;
}

double
ms_since(Clock::time_point t)
{
	return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

/* Where the code at that address is: its module and the offset in it */
std::string
where(const void *address)
{
	char text[512] = "?";

	if (!address)
		return text;
#if defined(_WIN32)
	HMODULE module = nullptr;

	if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
	                       static_cast<LPCSTR>(address), &module)) {
		char name[MAX_PATH] = "";

		GetModuleFileNameA(module, name, MAX_PATH);
		const char *const base = std::strrchr(name, '\\') ? std::strrchr(name, '\\') + 1 : name;
		std::snprintf(text, sizeof(text), "%s+0x%" PRIxPTR, base,
		              reinterpret_cast<uintptr_t>(address) - reinterpret_cast<uintptr_t>(module));
	}
#else
	Dl_info info;

	if (dladdr(address, &info) && info.dli_fname) {
		const char *const base = std::strrchr(info.dli_fname, '/') ? std::strrchr(info.dli_fname, '/') + 1 :
		                                                             info.dli_fname;
		std::snprintf(text, sizeof(text), "%s+0x%" PRIxPTR "%s%s", base,
		              reinterpret_cast<uintptr_t>(address) - reinterpret_cast<uintptr_t>(info.dli_fbase),
		              info.dli_sname ? " " : "", info.dli_sname ? info.dli_sname : "");
	}
#endif
	return text;
}

void
failed(const char *what, VkResult result)
{
	State &s = state();

	if (s.failures_told++ < 40)
		std::fprintf(stderr, "diag: FAILED: %s: VkResult %d (sending %u, %.3f s)\n", what, static_cast<int>(result),
		             s.sendings + 1, ms_since(s.start) / 1000.0);
}

void
check_thread(const char *what)
{
	State &s = state();
	const std::thread::id now = std::this_thread::get_id();

	if (!s.thread_set) {
		s.thread = now;
		s.thread_set = true;
	} else if (now != s.thread && !s.other_thread_told) {
		s.other_thread_told = true;
		std::fprintf(stderr, "diag: ERROR: %s from another thread than the first sending's: the queue is not "
		                     "used by one thread alone\n",
		             what);
	}
}

/* A step written: its record, its two words on the card made 0 and the
 * first one written when the card begins it */
uint32_t
open_step(VkCommandBuffer cb, Step step)
{
	State &s = state();
	const std::lock_guard<std::recursive_mutex> guard(s.lock);

	step.seq = ++s.seq;
	step.sending = s.sendings + 1;
	s.steps[step.seq % SLOTS] = step;
	if (!s.current.first)
		s.current.first = step.seq;
	s.current.last = step.seq;
	if (s.mark) {
		const uint32_t slot = step.seq % SLOTS;

		s.slots[2 * slot] = 0;
		s.slots[2 * slot + 1] = 0;
		s.mark(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, s.marks, 8 * VkDeviceSize{ slot }, step.seq);
	}
	return step.seq;
}

/* The second word, written once the card has ended the step */
void
close_step(VkCommandBuffer cb, uint32_t seq)
{
	State &s = state();

	if (s.mark && seq)
		s.mark(cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, s.marks, 8 * VkDeviceSize{ seq % SLOTS } + 4, seq);
}

ImageInfo
image_info(VkImage image)
{
	State &s = state();
	const std::lock_guard<std::recursive_mutex> guard(s.lock);
	const auto found = s.images.find(image);

	return found == s.images.end() ? ImageInfo{ 0, 0, 0 } : found->second;
}

Step
image_step(Kind kind, VkImage image, const void *caller)
{
	const ImageInfo info = image_info(image);
	Step step;

	step.kind = kind;
	step.w = info.w;
	step.h = info.h;
	step.format = info.format;
	step.caller = caller;
	return step;
}

/* The steps of the card, as the marks tell them: those begun and not
 * ended, and the last ones ended around them */
void
tell_steps()
{
	State &s = state();

	if (!s.seq)
		return;
	if (!s.mark)
		std::fprintf(stderr, "diag: no marks on this card (no VK_AMD_buffer_marker): the steps below were "
		                     "written, not known to be run\n");

	const uint32_t first = s.seq > SLOTS - 1 ? s.seq - (SLOTS - 1) : 1;
	uint32_t last_ended = 0, first_open = 0;
	std::vector<uint32_t> open;

	for (uint32_t seq = first; s.mark && seq <= s.seq; seq++) {
		const uint32_t slot = seq % SLOTS;
		const bool begun = s.slots[2 * slot] == seq, ended = s.slots[2 * slot + 1] == seq;

		if (ended)
			last_ended = seq;
		else if (begun) {
			open.push_back(seq);
			if (!first_open)
				first_open = seq;
		}
	}
	if (s.mark)
		std::fprintf(stderr, "diag: steps: %u written, %u sent in %u sendings; last ended #%u; begun and not ended: "
		                     "%zu\n",
		             s.seq, s.current.first ? s.current.first - 1 : s.seq, s.sendings, last_ended, open.size());

	const uint32_t around = first_open ? first_open : last_ended ? last_ended : s.seq;
	const uint32_t from = std::max(first, around > 12 ? around - 12 : 1u);
	const uint32_t to = std::min(s.seq, around + 12);

	for (uint32_t seq = from; seq <= to; seq++) {
		const Step &step = s.steps[seq % SLOTS];
		const uint32_t slot = seq % SLOTS;
		const char *status = !s.mark                        ? "" :
		                     s.slots[2 * slot + 1] == seq   ? "ended" :
		                     s.slots[2 * slot] == seq       ? "BEGUN, NOT ENDED" :
		                     step.sending > s.sendings      ? "not sent yet" :
		                                                      "not reached";

		char bytes[32] = "";

		if (step.bytes)
			std::snprintf(bytes, sizeof(bytes), ", %" PRIu64 " bytes", step.bytes);
		std::fprintf(stderr, "diag:   #%u sending %u: %s %ux%u format %d%s%s from %s: %s\n", seq, step.sending,
		             KIND_NAMES[step.kind], step.w, step.h, step.format, step.depth ? " +depth" : "", bytes,
		             where(step.caller).c_str(), status);
	}
	for (const uint32_t seq : open)
		if (seq > to || seq < from) {
			const Step &step = s.steps[seq % SLOTS];

			std::fprintf(stderr, "diag:   #%u sending %u: %s %ux%u format %d from %s: BEGUN, NOT ENDED\n", seq,
			             step.sending, KIND_NAMES[step.kind], step.w, step.h, step.format,
			             where(step.caller).c_str());
		}
}

void
tell_frames()
{
	State &s = state();
	const uint32_t n = std::min(s.sendings, KEPT);

	std::fprintf(stderr, "diag: the last %u sendings (ms since the start, waited for the card, steps, pipelines "
	                     "made, VkResult of the image acquired and shown, 1: none):\n",
	             n);
	for (uint32_t i = s.sendings - n; i < s.sendings; i++) {
		const Sending &f = s.frames[i % KEPT];
		char notes[256] = "";
		size_t at = 0;

		for (unsigned k = 0; k < f.noted && at < sizeof(notes); k++)
			at += static_cast<size_t>(std::snprintf(notes + at, sizeof(notes) - at, ", %s %" PRIu64,
			                                        f.notes[k].what, f.notes[k].value));
		std::fprintf(stderr, "diag:   %u: %.1f ms, waited %.1f ms, steps #%u-#%u, %u pipelines, acquire %d (%.1f ms) "
		                     "image %u, present %d%s\n",
		             f.number, f.at_ms, f.waited_ms, f.first, f.last, f.pipelines, f.acquired, f.acquire_ms, f.image,
		             f.presented, notes);
	}
}

void
tell_fault(VkResult lost)
{
	State &s = state();

	if (lost != VK_ERROR_DEVICE_LOST)
		return;
	if (!s.fault) {
		std::fprintf(stderr, "diag: no report of the card itself (no VK_EXT_device_fault)\n");
		return;
	}

	VkDeviceFaultCountsEXT counts{ VK_STRUCTURE_TYPE_DEVICE_FAULT_COUNTS_EXT, nullptr, 0, 0, 0 };
	VkResult result = s.fault(s.device, &counts, nullptr);

	if (result != VK_SUCCESS && result != VK_INCOMPLETE) {
		std::fprintf(stderr, "diag: the card's report: none (VkResult %d)\n", static_cast<int>(result));
		return;
	}

	std::vector<VkDeviceFaultAddressInfoEXT> addresses(counts.addressInfoCount);
	std::vector<VkDeviceFaultVendorInfoEXT> vendor(counts.vendorInfoCount);
	std::vector<uint8_t> binary(static_cast<size_t>(counts.vendorBinarySize));
	VkDeviceFaultInfoEXT info{ VK_STRUCTURE_TYPE_DEVICE_FAULT_INFO_EXT, nullptr, {}, addresses.data(), vendor.data(),
		                   binary.empty() ? nullptr : binary.data() };

	result = s.fault(s.device, &counts, &info);
	std::fprintf(stderr, "diag: the card's report (VkResult %d): \"%s\", %u addresses, %u vendor infos, %" PRIu64
	                     " bytes of vendor binary\n",
	             static_cast<int>(result), info.description, counts.addressInfoCount, counts.vendorInfoCount,
	             static_cast<uint64_t>(counts.vendorBinarySize));

	static const char *const TYPES[] = { "none",
		                             "read of an invalid address",
		                             "write to an invalid address",
		                             "execution of an invalid address",
		                             "instruction pointer unknown",
		                             "instruction pointer invalid",
		                             "instruction pointer of the fault" };
	for (uint32_t i = 0; i < counts.addressInfoCount; i++) {
		const VkDeviceFaultAddressInfoEXT &a = addresses[i];
		const unsigned type = static_cast<unsigned>(a.addressType);

		std::fprintf(stderr, "diag:   address 0x%016" PRIx64 " (to 0x%" PRIx64 "): %s\n",
		             static_cast<uint64_t>(a.reportedAddress), static_cast<uint64_t>(a.addressPrecision),
		             type < 7 ? TYPES[type] : "?");
	}
	for (uint32_t i = 0; i < counts.vendorInfoCount; i++)
		std::fprintf(stderr, "diag:   vendor: \"%s\" code 0x%" PRIx64 " data 0x%" PRIx64 "\n", vendor[i].description,
		             vendor[i].vendorFaultCode, vendor[i].vendorFaultData);
	if (!binary.empty()) {
		const std::string path = s.folder + "odin-gpu-fault.bin";

		if (FILE *out = std::fopen(path.c_str(), "wb")) {
			std::fwrite(binary.data(), 1, binary.size(), out);
			std::fclose(out);
			std::fprintf(stderr, "diag:   vendor binary written to %s\n", path.c_str());
		}
	}
}

void
tell_memory()
{
	State &s = state();

	for (uint32_t t = 0; t < s.memory.memoryTypeCount; t++)
		if (s.allocated[t])
			std::fprintf(stderr, "diag: memory type %u (heap %u): %" PRIu64 " MB held by Odin\n", t,
			             s.memory.memoryTypes[t].heapIndex, static_cast<uint64_t>(s.allocated[t] >> 20));
	if (!s.memory2 || !s.want_budget)
		return;

	VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{};
	budget.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT;
	VkPhysicalDeviceMemoryProperties2 props{ VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2, &budget, {} };

	s.memory2(s.gpu, &props);
	for (uint32_t h = 0; h < props.memoryProperties.memoryHeapCount; h++)
		std::fprintf(stderr, "diag: heap %u: %" PRIu64 " MB, budget %" PRIu64 " MB, used %" PRIu64 " MB\n", h,
		             static_cast<uint64_t>(props.memoryProperties.memoryHeaps[h].size >> 20),
		             static_cast<uint64_t>(budget.heapBudget[h] >> 20),
		             static_cast<uint64_t>(budget.heapUsage[h] >> 20));
}

void
tell_modules()
{
#if defined(_WIN32)
	using Enum = BOOL(WINAPI *)(HANDLE, HMODULE *, DWORD, LPDWORD);
	const auto enumerate =
		reinterpret_cast<Enum>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "K32EnumProcessModules"));
	HMODULE modules[1024];
	DWORD bytes = 0;

	if (!enumerate || !enumerate(GetCurrentProcess(), modules, sizeof(modules), &bytes))
		return;
	std::string line = "diag: modules:";
	for (DWORD i = 0; i < bytes / sizeof(HMODULE); i++) {
		char name[MAX_PATH] = "";

		GetModuleFileNameA(modules[i], name, MAX_PATH);
		line += ' ';
		line += std::strrchr(name, '\\') ? std::strrchr(name, '\\') + 1 : name;
	}
	std::fprintf(stderr, "%s\n", line.c_str());
#endif
}

void
finish_sending()
{
	State &s = state();
	const std::lock_guard<std::recursive_mutex> guard(s.lock);

	s.current.number = ++s.sendings;
	s.current.at_ms = ms_since(s.start);
	s.frames[(s.current.number - 1) % KEPT] = s.current;
	s.current = {};
}

/* The calls watched */

VKAPI_ATTR VkResult VKAPI_CALL
submit2(VkQueue queue, uint32_t count, const VkSubmitInfo2 *info, VkFence fence)
{
	State &s = state();

	check_thread("vkQueueSubmit2");
	const VkResult result = s.real.vkQueueSubmit2(queue, count, info, fence);
	finish_sending();
	if (result != VK_SUCCESS)
		failed("vkQueueSubmit2", result);
	else if (s.serial && fence) {
		const Clock::time_point t = Clock::now();
		const VkResult waited = s.real.vkWaitForFences(s.device, 1, &fence, VK_TRUE, UINT64_C(10000000000));
		const double ms = ms_since(t);

		s.frames[(s.sendings - 1) % KEPT].waited_ms = ms;
		if (waited != VK_SUCCESS)
			failed("waiting for the card after a sending (ODIN_VK_SERIAL)", waited);
		if (ms > SLOW_MS && s.slow_told++ < 20)
			std::fprintf(stderr, "diag: sending %u took the card %.0f ms\n", s.sendings, ms);
	}
	if (s.test_lost && s.sendings == static_cast<uint32_t>(s.test_lost)) {
		report("a test of the report (ODIN_VK_DIAG_TEST_LOST): nothing was lost", VK_SUCCESS);
		s.reporting = false;
	}
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
present(VkQueue queue, const VkPresentInfoKHR *info)
{
	State &s = state();

	check_thread("vkQueuePresentKHR");
	const VkResult result = s.real.vkQueuePresentKHR(queue, info);
	if (s.sendings)
		s.frames[(s.sendings - 1) % KEPT].presented = result;
	if (result != VK_SUCCESS)
		failed("vkQueuePresentKHR", result);
	return result;
}

/* Odin takes any failure here for a chain to make again: a lost card is
 * told and stops it, as it would later anyway */
VKAPI_ATTR VkResult VKAPI_CALL
acquire(VkDevice device, VkSwapchainKHR chain, uint64_t timeout, VkSemaphore semaphore, VkFence fence,
        uint32_t *index)
{
	State &s = state();
	const Clock::time_point t = Clock::now();

	check_thread("vkAcquireNextImageKHR");
	const VkResult result = s.real.vkAcquireNextImageKHR(device, chain, timeout, semaphore, fence, index);
	s.current.acquired = result;
	s.current.acquire_ms = ms_since(t);
	s.current.image = *index;
	if (result != VK_SUCCESS)
		failed("vkAcquireNextImageKHR", result);
	if (result == VK_ERROR_DEVICE_LOST) {
		report("acquiring an image of the window", result);
		std::abort();
	}
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
wait_fences(VkDevice device, uint32_t count, const VkFence *fences, VkBool32 all, uint64_t timeout)
{
	State &s = state();
	const Clock::time_point t = Clock::now();
	const VkResult result = s.real.vkWaitForFences(device, count, fences, all, timeout);
	const double ms = ms_since(t);

	s.current.waited_ms = std::max(s.current.waited_ms, ms);
	if (result != VK_SUCCESS)
		failed("vkWaitForFences", result);
	if (ms > SLOW_MS && s.slow_told++ < 20) {
		std::fprintf(stderr, "diag: waited %.0f ms for the card (sending %u, %.3f s)\n", ms, s.sendings,
		             ms_since(s.start) / 1000.0);
		tell_steps();
	}
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
queue_idle(VkQueue queue)
{
	const VkResult result = state().real.vkQueueWaitIdle(queue);

	if (result != VK_SUCCESS)
		failed("vkQueueWaitIdle", result);
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
device_idle(VkDevice device)
{
	const VkResult result = state().real.vkDeviceWaitIdle(device);

	if (result != VK_SUCCESS)
		failed("vkDeviceWaitIdle", result);
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
allocate(VkDevice device, const VkMemoryAllocateInfo *info, const VkAllocationCallbacks *callbacks,
         VkDeviceMemory *memory)
{
	State &s = state();
	const VkResult result = s.real.vkAllocateMemory(device, info, callbacks, memory);
	const std::lock_guard<std::recursive_mutex> guard(s.lock);

	if (result == VK_SUCCESS && info->memoryTypeIndex < VK_MAX_MEMORY_TYPES) {
		s.allocations[*memory] = { info->allocationSize, info->memoryTypeIndex };
		s.allocated[info->memoryTypeIndex] += info->allocationSize;
	} else if (result != VK_SUCCESS) {
		std::fprintf(stderr, "diag: FAILED: %" PRIu64 " bytes of memory type %u: VkResult %d\n",
		             static_cast<uint64_t>(info->allocationSize), info->memoryTypeIndex, static_cast<int>(result));
		tell_memory();
	}
	return result;
}

VKAPI_ATTR void VKAPI_CALL
free_memory(VkDevice device, VkDeviceMemory memory, const VkAllocationCallbacks *callbacks)
{
	State &s = state();

	s.real.vkFreeMemory(device, memory, callbacks);
	const std::lock_guard<std::recursive_mutex> guard(s.lock);
	const auto found = s.allocations.find(memory);
	if (found != s.allocations.end()) {
		s.allocated[found->second.second] -= found->second.first;
		s.allocations.erase(found);
	}
}

VKAPI_ATTR VkResult VKAPI_CALL
pipelines(VkDevice device, VkPipelineCache cache, uint32_t count, const VkGraphicsPipelineCreateInfo *infos,
          const VkAllocationCallbacks *callbacks, VkPipeline *made)
{
	State &s = state();
	const Clock::time_point t = Clock::now();
	const VkResult result = s.real.vkCreateGraphicsPipelines(device, cache, count, infos, callbacks, made);
	const double ms = ms_since(t);

	s.current.pipelines += count;
	if (result != VK_SUCCESS)
		failed("vkCreateGraphicsPipelines", result);
	if (ms > 100.0 && s.pipelines_told++ < 30)
		std::fprintf(stderr, "diag: %u pipelines made in %.0f ms (sending %u)\n", count, ms, s.sendings + 1);
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
make_chain(VkDevice device, const VkSwapchainCreateInfoKHR *info, const VkAllocationCallbacks *callbacks,
           VkSwapchainKHR *chain)
{
	State &s = state();
	const VkResult result = s.real.vkCreateSwapchainKHR(device, info, callbacks, chain);

	std::fprintf(stderr, "diag: swap chain %ux%u, %u images, format %d, colour space %d, present mode %d: VkResult "
	                     "%d (sending %u)\n",
	             info->imageExtent.width, info->imageExtent.height, info->minImageCount,
	             static_cast<int>(info->imageFormat), static_cast<int>(info->imageColorSpace),
	             static_cast<int>(info->presentMode), static_cast<int>(result), s.sendings + 1);
	return result;
}

VKAPI_ATTR VkResult VKAPI_CALL
make_image(VkDevice device, const VkImageCreateInfo *info, const VkAllocationCallbacks *callbacks, VkImage *image)
{
	State &s = state();
	const VkResult result = s.real.vkCreateImage(device, info, callbacks, image);

	if (result == VK_SUCCESS) {
		const std::lock_guard<std::recursive_mutex> guard(s.lock);

		s.images[*image] = { info->extent.width, info->extent.height, static_cast<int32_t>(info->format) };
	} else {
		failed("vkCreateImage", result);
	}
	return result;
}

VKAPI_ATTR void VKAPI_CALL
destroy_image(VkDevice device, VkImage image, const VkAllocationCallbacks *callbacks)
{
	State &s = state();

	s.real.vkDestroyImage(device, image, callbacks);
	const std::lock_guard<std::recursive_mutex> guard(s.lock);
	s.images.erase(image);
}

VKAPI_ATTR VkResult VKAPI_CALL
make_view(VkDevice device, const VkImageViewCreateInfo *info, const VkAllocationCallbacks *callbacks,
          VkImageView *view)
{
	State &s = state();
	const VkResult result = s.real.vkCreateImageView(device, info, callbacks, view);

	if (result == VK_SUCCESS) {
		const std::lock_guard<std::recursive_mutex> guard(s.lock);

		s.views[*view] = info->image;
	} else {
		failed("vkCreateImageView", result);
	}
	return result;
}

VKAPI_ATTR void VKAPI_CALL
destroy_view(VkDevice device, VkImageView view, const VkAllocationCallbacks *callbacks)
{
	State &s = state();

	s.real.vkDestroyImageView(device, view, callbacks);
	const std::lock_guard<std::recursive_mutex> guard(s.lock);
	s.views.erase(view);
}

VKAPI_ATTR void VKAPI_CALL
begin_rendering(VkCommandBuffer cb, const VkRenderingInfo *info)
{
	State &s = state();
	Step step;

	step.kind = PASS;
	step.caller = __builtin_return_address(0);
	step.w = info->renderArea.extent.width;
	step.h = info->renderArea.extent.height;
	step.depth = info->pDepthAttachment && info->pDepthAttachment->imageView;
	if (info->colorAttachmentCount && info->pColorAttachments[0].imageView) {
		VkImage image = VK_NULL_HANDLE;
		{
			const std::lock_guard<std::recursive_mutex> guard(s.lock);
			const auto found = s.views.find(info->pColorAttachments[0].imageView);

			if (found != s.views.end())
				image = found->second;
		}
		step.format = image_info(image).format;
	}

	const uint32_t seq = open_step(cb, step);
	{
		const std::lock_guard<std::recursive_mutex> guard(s.lock);

		s.open[cb] = seq;
	}
	s.real.vkCmdBeginRendering(cb, info);
}

VKAPI_ATTR void VKAPI_CALL
end_rendering(VkCommandBuffer cb)
{
	State &s = state();
	uint32_t seq = 0;

	s.real.vkCmdEndRendering(cb);
	{
		const std::lock_guard<std::recursive_mutex> guard(s.lock);
		const auto found = s.open.find(cb);

		if (found != s.open.end()) {
			seq = found->second;
			s.open.erase(found);
		}
	}
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
clear_colour(VkCommandBuffer cb, VkImage image, VkImageLayout layout, const VkClearColorValue *colour, uint32_t count,
             const VkImageSubresourceRange *ranges)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(CLEAR, image, __builtin_return_address(0)));

	s.real.vkCmdClearColorImage(cb, image, layout, colour, count, ranges);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
clear_depth(VkCommandBuffer cb, VkImage image, VkImageLayout layout, const VkClearDepthStencilValue *value,
            uint32_t count, const VkImageSubresourceRange *ranges)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(CLEAR_DEPTH, image, __builtin_return_address(0)));

	s.real.vkCmdClearDepthStencilImage(cb, image, layout, value, count, ranges);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
blit(VkCommandBuffer cb, VkImage from, VkImageLayout from_layout, VkImage to, VkImageLayout to_layout, uint32_t count,
     const VkImageBlit *regions, VkFilter filter)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(BLIT, from, __builtin_return_address(0)));

	s.real.vkCmdBlitImage(cb, from, from_layout, to, to_layout, count, regions, filter);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
copy_image(VkCommandBuffer cb, VkImage from, VkImageLayout from_layout, VkImage to, VkImageLayout to_layout,
           uint32_t count, const VkImageCopy *regions)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(COPY_IMAGE, from, __builtin_return_address(0)));

	s.real.vkCmdCopyImage(cb, from, from_layout, to, to_layout, count, regions);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
buffer_to_image(VkCommandBuffer cb, VkBuffer from, VkImage to, VkImageLayout layout, uint32_t count,
                const VkBufferImageCopy *regions)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(BUFFER_TO_IMAGE, to, __builtin_return_address(0)));

	s.real.vkCmdCopyBufferToImage(cb, from, to, layout, count, regions);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
image_to_buffer(VkCommandBuffer cb, VkImage from, VkImageLayout layout, VkBuffer to, uint32_t count,
                const VkBufferImageCopy *regions)
{
	State &s = state();
	const uint32_t seq = open_step(cb, image_step(IMAGE_TO_BUFFER, from, __builtin_return_address(0)));

	s.real.vkCmdCopyImageToBuffer(cb, from, layout, to, count, regions);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
copy_buffer(VkCommandBuffer cb, VkBuffer from, VkBuffer to, uint32_t count, const VkBufferCopy *regions)
{
	State &s = state();
	Step step;

	step.kind = COPY_BUFFER;
	step.caller = __builtin_return_address(0);
	for (uint32_t i = 0; i < count; i++)
		step.bytes += regions[i].size;
	const uint32_t seq = open_step(cb, step);
	s.real.vkCmdCopyBuffer(cb, from, to, count, regions);
	close_step(cb, seq);
}

VKAPI_ATTR void VKAPI_CALL
fill(VkCommandBuffer cb, VkBuffer buffer, VkDeviceSize offset, VkDeviceSize size, uint32_t value)
{
	State &s = state();
	Step step;

	step.kind = FILL;
	step.caller = __builtin_return_address(0);
	step.bytes = size == VK_WHOLE_SIZE ? 0 : size;
	const uint32_t seq = open_step(cb, step);
	s.real.vkCmdFillBuffer(cb, buffer, offset, size, value);
	close_step(cb, seq);
}

#if defined(_WIN32)
LONG WINAPI
crashed(EXCEPTION_POINTERS *info)
{
	State &s = state();
	const EXCEPTION_RECORD &record = *info->ExceptionRecord;

	std::fprintf(stderr, "diag: CRASH of the processor: exception 0x%08lX at %s, thread %lu\n",
	             static_cast<unsigned long>(record.ExceptionCode), where(record.ExceptionAddress).c_str(),
	             static_cast<unsigned long>(GetCurrentThreadId()));
	if (record.ExceptionCode == EXCEPTION_ACCESS_VIOLATION && record.NumberParameters >= 2)
		std::fprintf(stderr, "diag:   %s of 0x%016" PRIxPTR "\n",
		             record.ExceptionInformation[0] == 0 ? "read" :
		             record.ExceptionInformation[0] == 1 ? "write" :
		                                                   "execution",
		             static_cast<uintptr_t>(record.ExceptionInformation[1]));
	report("a crash of the processor", VK_SUCCESS);

	using Dump = BOOL(WINAPI *)(HANDLE, DWORD, HANDLE, MINIDUMP_TYPE, PMINIDUMP_EXCEPTION_INFORMATION,
	                            PMINIDUMP_USER_STREAM_INFORMATION, PMINIDUMP_CALLBACK_INFORMATION);
	const HMODULE help = LoadLibraryW(L"dbghelp.dll");
	const auto dump = help ? reinterpret_cast<Dump>(GetProcAddress(help, "MiniDumpWriteDump")) : nullptr;
	const std::string path = s.folder + "odin-crash.dmp";
	const HANDLE file = dump ? CreateFileA(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
	                                       FILE_ATTRIBUTE_NORMAL, nullptr) :
	                           INVALID_HANDLE_VALUE;
	if (file != INVALID_HANDLE_VALUE) {
		MINIDUMP_EXCEPTION_INFORMATION exception{ GetCurrentThreadId(), info, FALSE };

		if (dump(GetCurrentProcess(), GetCurrentProcessId(), file,
		         static_cast<MINIDUMP_TYPE>(MiniDumpWithThreadInfo | MiniDumpWithIndirectlyReferencedMemory),
		         &exception, nullptr, nullptr))
			std::fprintf(stderr, "diag: minidump written to %s\n", path.c_str());
		CloseHandle(file);
	}
	std::fflush(stderr);
	return EXCEPTION_CONTINUE_SEARCH;
}
#endif

void
terminated()
{
	report("std::terminate (an exception nobody caught)", VK_SUCCESS);
	std::abort();
}

void
tell_computer(uint32_t loader)
{
#if defined(_WIN32)
	using Version = LONG(WINAPI *)(OSVERSIONINFOW *);
	const auto version = reinterpret_cast<Version>(GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "RtlGetVersion"));
	OSVERSIONINFOW os{};

	os.dwOSVersionInfoSize = sizeof(os);
	if (version && version(&os) == 0)
		std::fprintf(stderr, "diag: Windows %lu.%lu build %lu\n", os.dwMajorVersion, os.dwMinorVersion,
		             os.dwBuildNumber);
	char **const env = _environ;
#else
	struct utsname name;

	if (uname(&name) == 0)
		std::fprintf(stderr, "diag: %s %s %s\n", name.sysname, name.release, name.machine);
	char **const env = environ;
#endif
	std::fprintf(stderr, "diag: Vulkan loader %u.%u.%u\n", VK_API_VERSION_MAJOR(loader), VK_API_VERSION_MINOR(loader),
	             VK_API_VERSION_PATCH(loader));
	for (char **e = env; e && *e; e++)
		for (const char *prefix : { "VK_", "DISABLE_", "ENABLE_", "ODIN_", "SDL_" })
			if (std::strncmp(*e, prefix, std::strlen(prefix)) == 0) {
				std::fprintf(stderr, "diag: environment: %s\n", *e);
				break;
			}
}

} /* namespace */

void
begin()
{
	State &s = state();

	s.on = true;
	s.zero = env_flag("ODIN_VK_ZERO");
	s.serial = env_flag("ODIN_VK_SERIAL");
	s.no_cache = env_flag("ODIN_VK_NO_CACHE");
	s.test_lost = env_int("ODIN_VK_DIAG_TEST_LOST", 0);
	std::fprintf(stderr, "diag: a build to find why a card is lost; switches: zero %d, serial %d, no cache %d, test "
	                     "%d\n",
	             s.zero, s.serial, s.no_cache, s.test_lost);
#if defined(_WIN32)
	char path[MAX_PATH] = "";

	GetModuleFileNameA(nullptr, path, MAX_PATH);
	if (const char *slash = std::strrchr(path, '\\'))
		s.folder.assign(path, static_cast<size_t>(slash - path + 1));
	SetUnhandledExceptionFilter(crashed);
#endif
	std::set_terminate(terminated);
}

void
instance(const Functions &fn, VkInstance, uint32_t loader)
{
	uint32_t count = 0;

	tell_computer(loader);
	fn.vkEnumerateInstanceLayerProperties(&count, nullptr);
	std::vector<VkLayerProperties> layers(count);
	fn.vkEnumerateInstanceLayerProperties(&count, layers.data());
	for (const VkLayerProperties &layer : layers)
		std::fprintf(stderr, "diag: layer %s %u.%u.%u: %s\n", layer.layerName, VK_API_VERSION_MAJOR(layer.specVersion),
		             VK_API_VERSION_MINOR(layer.specVersion), VK_API_VERSION_PATCH(layer.specVersion),
		             layer.description);
	tell_modules();
}

void
extensions(const std::vector<VkExtensionProperties> &available, std::vector<const char *> &enabled)
{
	State &s = state();
	const auto has = [&](const char *name) {
		return std::any_of(available.begin(), available.end(),
		                   [&](const VkExtensionProperties &e) { return std::strcmp(e.extensionName, name) == 0; });
	};

	s.want_marker = has(VK_AMD_BUFFER_MARKER_EXTENSION_NAME);
	s.want_fault = has(VK_EXT_DEVICE_FAULT_EXTENSION_NAME);
	s.want_budget = has(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
	for (const auto &[want, name] : { std::pair{ s.want_marker, VK_AMD_BUFFER_MARKER_EXTENSION_NAME },
	                                  std::pair{ s.want_fault, VK_EXT_DEVICE_FAULT_EXTENSION_NAME },
	                                  std::pair{ s.want_budget, VK_EXT_MEMORY_BUDGET_EXTENSION_NAME } })
		if (want)
			enabled.push_back(name);
}

void
features(const Functions &fn, VkPhysicalDevice gpu, void *&next)
{
	State &s = state();

	if (!s.want_fault)
		return;
	s.fault_features = { VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FAULT_FEATURES_EXT, nullptr, VK_FALSE, VK_FALSE };
	VkPhysicalDeviceFeatures2 query{ VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, &s.fault_features, {} };
	fn.vkGetPhysicalDeviceFeatures2(gpu, &query);
	s.fault_features.pNext = next;
	next = &s.fault_features;
}

void
start(Functions &fn, VkInstance instance, VkPhysicalDevice gpu, VkDevice device, VkFormat depth,
      const std::vector<const char *> &extensions)
{
	State &s = state();
	uint32_t count = 0;

	s.instance = instance;
	s.gpu = gpu;
	s.device = device;
	fn.vkGetPhysicalDeviceMemoryProperties(gpu, &s.memory);
	s.memory2 = reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties2>(
		fn.vkGetInstanceProcAddr(instance, "vkGetPhysicalDeviceMemoryProperties2"));

	/* Every card, and the one taken: its driver */
	fn.vkEnumeratePhysicalDevices(instance, &count, nullptr);
	std::vector<VkPhysicalDevice> gpus(count);
	fn.vkEnumeratePhysicalDevices(instance, &count, gpus.data());
	for (const VkPhysicalDevice g : gpus) {
		VkPhysicalDeviceProperties p;

		fn.vkGetPhysicalDeviceProperties(g, &p);
		std::fprintf(stderr, "diag: card%s %s: vendor 0x%04X device 0x%04X type %d, Vulkan %u.%u.%u, driver 0x%08X\n",
		             g == gpu ? " TAKEN" : "", p.deviceName, p.vendorID, p.deviceID, static_cast<int>(p.deviceType),
		             VK_API_VERSION_MAJOR(p.apiVersion), VK_API_VERSION_MINOR(p.apiVersion),
		             VK_API_VERSION_PATCH(p.apiVersion), p.driverVersion);
	}
	VkPhysicalDeviceProperties p;
	fn.vkGetPhysicalDeviceProperties(gpu, &p);
	const auto properties2 = reinterpret_cast<PFN_vkGetPhysicalDeviceProperties2>(
		fn.vkGetInstanceProcAddr(instance, "vkGetPhysicalDeviceProperties2"));
	if (properties2 && p.apiVersion >= VK_API_VERSION_1_2) {
		VkPhysicalDeviceDriverProperties driver{};
		driver.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES;
		VkPhysicalDeviceProperties2 all{ VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &driver, {} };

		properties2(gpu, &all);
		std::fprintf(stderr, "diag: driver %d \"%s\" \"%s\", conformance %u.%u.%u.%u\n",
		             static_cast<int>(driver.driverID), driver.driverName, driver.driverInfo,
		             driver.conformanceVersion.major, driver.conformanceVersion.minor,
		             driver.conformanceVersion.subminor, driver.conformanceVersion.patch);
	}
	std::fprintf(stderr, "diag: limits: storage buffer range %u, image 2D %u, allocations %u, timestamp period "
	                     "%.2f; depth format %d\n",
	             p.limits.maxStorageBufferRange, p.limits.maxImageDimension2D, p.limits.maxMemoryAllocationCount,
	             static_cast<double>(p.limits.timestampPeriod), static_cast<int>(depth));
	for (uint32_t h = 0; h < s.memory.memoryHeapCount; h++)
		std::fprintf(stderr, "diag: heap %u: %" PRIu64 " MB, flags 0x%X\n", h,
		             static_cast<uint64_t>(s.memory.memoryHeaps[h].size >> 20), s.memory.memoryHeaps[h].flags);
	for (uint32_t t = 0; t < s.memory.memoryTypeCount; t++)
		std::fprintf(stderr, "diag: memory type %u: heap %u, flags 0x%X\n", t, s.memory.memoryTypes[t].heapIndex,
		             s.memory.memoryTypes[t].propertyFlags);
	std::string line = "diag: device extensions:";
	for (const char *e : extensions)
		line += std::string(" ") + e;
	std::fprintf(stderr, "%s\n", line.c_str());

	/* The card's report of a fault, and its marks: two words a step, in
	 * memory the processor reads after a loss */
	if (s.want_fault && s.fault_features.deviceFault)
		s.fault = reinterpret_cast<PFN_vkGetDeviceFaultInfoEXT>(fn.vkGetDeviceProcAddr(device, "vkGetDeviceFaultInfoEXT"));
	if (s.want_marker) {
		const auto mark =
			reinterpret_cast<PFN_vkCmdWriteBufferMarkerAMD>(fn.vkGetDeviceProcAddr(device, "vkCmdWriteBufferMarkerAMD"));
		const VkBufferCreateInfo info{ VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, nullptr, 0, 8 * VkDeviceSize{ SLOTS },
			                       VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_SHARING_MODE_EXCLUSIVE, 0, nullptr };
		VkMemoryRequirements needs;
		void *bytes = nullptr;

		if (mark && fn.vkCreateBuffer(device, &info, nullptr, &s.marks) == VK_SUCCESS) {
			fn.vkGetBufferMemoryRequirements(device, s.marks, &needs);
			for (uint32_t t = 0; t < s.memory.memoryTypeCount; t++) {
				const VkMemoryPropertyFlags flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
				                                    VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
				const VkMemoryAllocateInfo memory{ VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, nullptr, needs.size, t };

				if (!(needs.memoryTypeBits & (1u << t)) || (s.memory.memoryTypes[t].propertyFlags & flags) != flags)
					continue;
				if (fn.vkAllocateMemory(device, &memory, nullptr, &s.marks_memory) == VK_SUCCESS &&
				    fn.vkBindBufferMemory(device, s.marks, s.marks_memory, 0) == VK_SUCCESS &&
				    fn.vkMapMemory(device, s.marks_memory, 0, VK_WHOLE_SIZE, 0, &bytes) == VK_SUCCESS) {
					std::memset(bytes, 0, 8 * SLOTS);
					s.slots = static_cast<volatile uint32_t *>(bytes);
					s.mark = mark;
				}
				break;
			}
		}
	}
	std::fprintf(stderr, "diag: marks %s, card's report %s, memory budget %s\n", s.mark ? "on" : "NOT AVAILABLE",
	             s.fault ? "on" : "NOT AVAILABLE", s.want_budget ? "on" : "NOT AVAILABLE");

	/* Every call watched from now on: all of Odin holds this table by
	 * reference */
	s.real = fn;
	fn.vkQueueSubmit2 = submit2;
	fn.vkQueuePresentKHR = present;
	fn.vkAcquireNextImageKHR = acquire;
	fn.vkWaitForFences = wait_fences;
	fn.vkQueueWaitIdle = queue_idle;
	fn.vkDeviceWaitIdle = device_idle;
	fn.vkAllocateMemory = allocate;
	fn.vkFreeMemory = free_memory;
	fn.vkCreateGraphicsPipelines = pipelines;
	fn.vkCreateSwapchainKHR = make_chain;
	fn.vkCreateImage = make_image;
	fn.vkDestroyImage = destroy_image;
	fn.vkCreateImageView = make_view;
	fn.vkDestroyImageView = destroy_view;
	fn.vkCmdBeginRendering = begin_rendering;
	fn.vkCmdEndRendering = end_rendering;
	fn.vkCmdClearColorImage = clear_colour;
	fn.vkCmdClearDepthStencilImage = clear_depth;
	fn.vkCmdBlitImage = blit;
	fn.vkCmdCopyImage = copy_image;
	fn.vkCmdCopyBufferToImage = buffer_to_image;
	fn.vkCmdCopyImageToBuffer = image_to_buffer;
	fn.vkCmdCopyBuffer = copy_buffer;
	fn.vkCmdFillBuffer = fill;
}

void
stop()
{
	State &s = state();

	if (!s.device)
		return;
	s.mark = nullptr;
	s.slots = nullptr;
	s.real.vkDestroyBuffer(s.device, s.marks, nullptr);
	s.real.vkFreeMemory(s.device, s.marks_memory, nullptr);
	s.device = VK_NULL_HANDLE;
}

void
report(const char *what, VkResult result)
{
	State &s = state();

	if (!s.on || s.reporting.exchange(true))
		return;
	std::fprintf(stderr, "diag: ==== %s: VkResult %d, at %.3f s, after %u sendings ====\n", what,
	             static_cast<int>(result), ms_since(s.start) / 1000.0, s.sendings);
	if (s.device) {
		tell_fault(result);
		tell_steps();
		tell_frames();
		tell_memory();
	}
	tell_modules();
	std::fprintf(stderr, "diag: ==== end of the report ====\n");
	std::fflush(stderr);
}

bool
zero()
{
	return state().zero;
}

bool
no_cache()
{
	return state().no_cache;
}

void
note(const char *what, uint64_t value)
{
	State &s = state();
	const std::lock_guard<std::recursive_mutex> guard(s.lock);

	if (s.current.noted < 4)
		s.current.notes[s.current.noted++] = { what, value };
}

} /* namespace odin::vk::diag */
