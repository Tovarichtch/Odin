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

#ifndef ODIN_VK_DIAG_HPP
#define ODIN_VK_DIAG_HPP

/* A build to find why a card is lost (DIAGNOSIS ONLY, never merged). It
 * tells, on stderr (odin.log), with "diag:": the computer, its Vulkan
 * layers and the modules in Odin's process, every card and the one taken;
 * every Vulkan call that fails; the card waited for long; and when
 * something goes wrong, all it knows: the card's own report of the fault
 * (VK_EXT_device_fault), which pass or copy the card had begun and not
 * ended (a mark before and after each, VK_AMD_buffer_marker), the last
 * frames sent, the memory. A crash of the processor (Windows) is told the
 * same, with a minidump beside the program.
 *
 * Switches, to test a cause: ODIN_VK_ZERO=1, all new memory of the card 0;
 * ODIN_VK_SERIAL=1, the card waited for after each sending;
 * ODIN_VK_NO_CACHE=1, no pipeline read back from the disk;
 * ODIN_VK_DIAG_TEST_LOST=<n>, the report printed at sending n (only to
 * see it). */

#include "odin/host/gfx/vk_common.hpp"

#include <vector>

namespace odin::vk::diag {

/* At the start of Context::make: the switches, the crash handlers */
void begin();
/* The instance made: what the computer has */
void instance(const Functions &fn, VkInstance instance, uint32_t loader);
/* The extensions of the device it adds where the card has them, and their
 * features chained to `next` (kept until the device is made) */
void extensions(const std::vector<VkExtensionProperties> &available, std::vector<const char *> &enabled);
void features(const Functions &fn, VkPhysicalDevice gpu, void *&next);
/* The device made: what the card is; its calls watched from then on */
void start(Functions &fn, VkInstance instance, VkPhysicalDevice gpu, VkDevice device, VkFormat depth,
           const std::vector<const char *> &extensions);
/* Before the device goes: what it made of its own */
void stop();
/* All it knows, after `what` failed (Context aborts then) */
void report(const char *what, VkResult result);
bool zero();
bool no_cache();
/* A number of the frame being written, kept with it (the PowerVR's
 * fragments...) */
void note(const char *what, uint64_t value);

} /* namespace odin::vk::diag */

#endif /* ODIN_VK_DIAG_HPP */
