/*
	broadcom_cv.h: contactless support for Broadcom ControlVault 3 readers
	Copyright (C) 2026   Michaël Guay-Lambert

	This library is free software; you can redistribute it and/or
	modify it under the terms of the GNU Lesser General Public
	License as published by the Free Software Foundation; either
	version 2.1 of the License, or (at your option) any later version.

	This library is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
	Lesser General Public License for more details.

	You should have received a copy of the GNU Lesser General Public License
	along with this library; if not, write to the Free Software Foundation,
	Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
*/

#ifndef __BROADCOM_CV_H__
#define __BROADCOM_CV_H__

#include <stdbool.h>

#include "ccid.h"

void BroadcomCV_NfcStart(CcidDesc * ccid_reader);
void BroadcomCV_NfcStop(CcidDesc * ccid_reader);

/* false while the NFC controller is being started: the slot status can not
 * be trusted then, and a command sent to a card would be lost */
bool BroadcomCV_NfcReady(CcidDesc * ccid_reader);

#endif
