/*
	broadcom_cv.c: contactless support for Broadcom ControlVault 3 readers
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

/*
 * The contactless CCID interface of a Broadcom ControlVault 3 (58200) only
 * reports cards when the NFC controller behind it has been started, and the
 * controller is driven through a separate vendor-specific interface
 * ("Broadcom NFP"), not through CCID.
 *
 * Two things are needed:
 * - send the NFC start-up sequence (NCI commands) on that interface;
 * - keep a read pending on its bulk IN endpoint while the reader is in use.
 *   While a card is in the field the controller sends a 4-byte frame
 *   (ff ff ff 00) about every 2.4 seconds. If nobody reads it the controller
 *   drops the card after a few seconds and the contactless slot reports no
 *   card.
 *
 * Both are done in a thread, so opening the reader is not delayed. Until
 * the controller is started the contactless slot reports no card: a command
 * sent to a card then would get no answer.
 *
 * A card left active by a previous user (pcscd restarted) is kept if the
 * controller is not restarted, but is lost until moved if it is. So the
 * controller is only started if no card is active, and it is switched off
 * first so that a card it dropped is reset by the RF field going off.
 *
 * The controller is started with four standard NCI commands (NFC Forum
 * NFC Controller Interface): CORE_RESET, CORE_INIT, RF_DISCOVER_MAP and
 * RF_DISCOVER, limited to what a smart card reader needs (ISO-DEP cards,
 * NFC-A and NFC-B polling). The USB framing of NCI messages and the
 * vendor control requests were first documented by controlvault2-nfc-enable
 * https://github.com/jacekkow/controlvault2-nfc-enable
 */

#include <config.h>

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <ifdhandler.h>
#include <libusb.h>

#include "ccid.h"
#include "defs.h"
#include "debug.h"
#include "ccid_usb.h"
#include "broadcom_cv.h"

/* USB interface of the contactless CCID reader */
#define CV_CONTACTLESS_INTERFACE 2
/* USB interface of the NFC controller ("Broadcom NFP") */
#define CV_NFC_INTERFACE 3

#define CV_PACKET_SIZE 64
#define CV_WRITE_TIMEOUT 1000 /* ms */
#define CV_ANSWER_TIMEOUT 2000 /* ms */
#define CV_POLL_TIMEOUT 500 /* ms */

/* keep-alive frames come about every 2.4 s while a card is active */
#define CV_KEEP_ALIVE_WAIT 3000 /* ms */

/* time the controller stays switched off before a start-up */
#define CV_POWER_OFF_TIME 500 /* ms */

/* start-up attempts in a row before giving up */
#define CV_START_ATTEMPTS 5

/* vendor requests to the NFC interface, without data stage */
#define CV_REQUEST_TYPE (LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE)
/* wValue 0: switch the controller off, 1: on */
#define CV_REQUEST_POWER 0
/* wValue 0: keep the controller awake, 1: let it sleep again */
#define CV_REQUEST_WAKE 1

/* NCI message type, in the first byte of a message */
#define NCI_MT_MASK 0xE0
#define NCI_MT_RSP 0x40
#define NCI_MT_NTF 0x60
#define NCI_STATUS_OK 0x00

static const unsigned char CV_KEEP_ALIVE[] = { 0xFF, 0xFF, 0xFF, 0x00 };

struct broadcom_cv_nfc
{
	CcidDesc *ccid_reader;
	libusb_device_handle *dev_handle;
	unsigned char bulk_in;
	unsigned char bulk_out;
	pthread_t thread;
	_Atomic bool stop;
	/* the controller is started, the slot status can be trusted */
	_Atomic bool ready;
	/* set when the reader is unplugged */
	_Atomic bool *disconnected;
};

/* CORE_RESET_CMD: keep the configuration */
static const unsigned char NCI_CORE_RESET[] = { 0x20, 0x00, 0x01, 0x00 };

/* CORE_INIT_CMD */
static const unsigned char NCI_CORE_INIT[] = { 0x20, 0x01, 0x00 };

/* RF_DISCOVER_MAP_CMD: one mapping, ISO-DEP protocol in poll mode to the
 * ISO-DEP RF interface */
static const unsigned char NCI_RF_DISCOVER_MAP[] = {
	0x21, 0x00, 0x04, 0x01, 0x04, 0x01, 0x02
};

/* RF_DISCOVER_CMD: poll NFC-A and NFC-B, in every discovery period */
static const unsigned char NCI_RF_DISCOVER[] = {
	0x21, 0x03, 0x05, 0x02, 0x00, 0x01, 0x01, 0x01
};

static bool cv_control(struct broadcom_cv_nfc *nfc, int request, int value)
{
	int r = libusb_control_transfer(nfc->dev_handle, CV_REQUEST_TYPE,
		request, value, CV_NFC_INTERFACE, NULL, 0, CV_WRITE_TIMEOUT);

	if (r < 0)
	{
		DEBUG_CRITICAL4("NFC control %d/%d failed: %s", request, value,
			libusb_error_name(r));
		return false;
	}
	return true;
}

static int cv_read(struct broadcom_cv_nfc *nfc, unsigned char *buffer,
	int *length, int timeout)
{
	return libusb_bulk_transfer(nfc->dev_handle, nfc->bulk_in, buffer,
		CV_PACKET_SIZE, length, timeout);
}

static bool is_keep_alive(const unsigned char *buffer, int length)
{
	return length == sizeof(CV_KEEP_ALIVE)
		&& 0 == memcmp(buffer, CV_KEEP_ALIVE, sizeof(CV_KEEP_ALIVE));
}

/* Send one NCI command: 01 00 <length (2 bytes, big endian)> <command> */
static bool cv_send(struct broadcom_cv_nfc *nfc, const unsigned char *cmd,
	int length)
{
	unsigned char packet[4 + 255];
	int actual;
	int r;

	packet[0] = 0x01;
	packet[1] = 0x00;
	packet[2] = 0x00;
	packet[3] = length;
	memcpy(packet + 4, cmd, length);

	DEBUG_XXD("NFC put: ", packet, length + 4);
	r = libusb_bulk_transfer(nfc->dev_handle, nfc->bulk_out, packet,
		length + 4, &actual, CV_WRITE_TIMEOUT);
	if (r < 0)
	{
		DEBUG_CRITICAL2("NFC write failed: %s", libusb_error_name(r));
		return false;
	}
	return true;
}

/* Receive one packet: 00 00 <length (2 bytes, big endian)> <payload>
 * Keep-alive frames are skipped. The payload is returned in buffer. */
static bool cv_receive(struct broadcom_cv_nfc *nfc,
	unsigned char *buffer, int *length)
{
	unsigned char packet[CV_PACKET_SIZE];
	int actual;
	int expected;
	int r;

	do
	{
		r = cv_read(nfc, packet, &actual, CV_ANSWER_TIMEOUT);
		if (r < 0)
		{
			DEBUG_CRITICAL2("NFC read failed: %s", libusb_error_name(r));
			return false;
		}
	} while (is_keep_alive(packet, actual));

	if (actual < 4 || packet[0] != 0x00 || packet[1] != 0x00)
	{
		DEBUG_XXD("NFC unexpected answer: ", packet, actual);
		return false;
	}

	expected = (packet[2] << 8) + packet[3];
	*length = actual - 4;
	memcpy(buffer, packet + 4, *length);

	/* the rest of a long answer comes in more packets */
	while (*length < expected)
	{
		r = cv_read(nfc, packet, &actual, CV_ANSWER_TIMEOUT);
		if (r < 0)
		{
			DEBUG_CRITICAL2("NFC read failed: %s", libusb_error_name(r));
			return false;
		}
		if (0 == actual || *length + actual > 4 * CV_PACKET_SIZE)
		{
			DEBUG_CRITICAL3("NFC answer too long: %d bytes expected, %d read",
				expected, *length + actual);
			return false;
		}
		memcpy(buffer + *length, packet, actual);
		*length += actual;
	}

	DEBUG_XXD("NFC got: ", buffer, *length);
	return true;
}

/* Send one NCI command and check its response */
static bool cv_command(struct broadcom_cv_nfc *nfc, const unsigned char *cmd,
	int length)
{
	unsigned char answer[4 * CV_PACKET_SIZE];
	int answer_length;

	if (!cv_send(nfc, cmd, length))
		return false;

	/* skip notifications until the response */
	do
	{
		if (!cv_receive(nfc, answer, &answer_length))
			return false;
	} while (answer_length > 0
		&& NCI_MT_NTF == (answer[0] & NCI_MT_MASK));

	/* response with the same GID and OID, and status OK */
	if (answer_length < 4
		|| answer[0] != (NCI_MT_RSP | (cmd[0] & ~NCI_MT_MASK))
		|| answer[1] != cmd[1]
		|| answer[3] != NCI_STATUS_OK)
	{
		DEBUG_XXD("NFC command failed: ", answer, answer_length);
		return false;
	}
	return true;
}

/* A card is active when the controller sends keep-alive frames. Wait a
 * little longer than their period, since nobody read them for a while
 * before (pcscd restarted, reader reopened). */
static bool cv_card_active(struct broadcom_cv_nfc *nfc)
{
	unsigned char packet[CV_PACKET_SIZE];
	int actual;

	for (int waited = 0; waited < CV_KEEP_ALIVE_WAIT && !nfc->stop;
		waited += CV_POLL_TIMEOUT)
	{
		int r = cv_read(nfc, packet, &actual, CV_POLL_TIMEOUT);

		if (LIBUSB_ERROR_TIMEOUT == r)
			continue;
		if (r < 0)
			return false;
		if (is_keep_alive(packet, actual))
			return true;
	}
	return false;
}

static bool cv_start(struct broadcom_cv_nfc *nfc)
{
	/* Switch the controller off first: this also switches the RF field
	 * off, so that a card the controller dropped (nobody read the
	 * keep-alive frames for a while) is reset and found again. Without
	 * this, such a card is not found until it is moved, while the
	 * contactless slot may still report it. */
	if (!cv_control(nfc, CV_REQUEST_POWER, 0))
		return false;
	usleep(CV_POWER_OFF_TIME * 1000);

	/* power the controller on and keep it awake during the start-up */
	return cv_control(nfc, CV_REQUEST_POWER, 1)
		&& cv_control(nfc, CV_REQUEST_WAKE, 0)
		&& cv_command(nfc, NCI_CORE_RESET, sizeof(NCI_CORE_RESET))
		&& cv_command(nfc, NCI_CORE_INIT, sizeof(NCI_CORE_INIT))
		&& cv_command(nfc, NCI_RF_DISCOVER_MAP, sizeof(NCI_RF_DISCOVER_MAP))
		&& cv_command(nfc, NCI_RF_DISCOVER, sizeof(NCI_RF_DISCOVER))
		&& cv_control(nfc, CV_REQUEST_WAKE, 1);
}

/* Time the system spent suspended since boot, in seconds (0 if unknown) */
static time_t cv_suspended_time(void)
{
#ifdef CLOCK_BOOTTIME
	struct timespec boot, mono;

	if (clock_gettime(CLOCK_BOOTTIME, &boot) == 0
		&& clock_gettime(CLOCK_MONOTONIC, &mono) == 0)
		return boot.tv_sec - mono.tv_sec;
#endif
	return 0;
}

/* Keep a read pending, so that the controller keeps the card.
 * Returns when the read fails or the system was suspended: the controller
 * has to be started again after a resume, and the pending read is not
 * always cancelled by the suspend. */
static void cv_keep_reading(struct broadcom_cv_nfc *nfc)
{
	unsigned char packet[CV_PACKET_SIZE];
	int actual;
	int r;
	time_t suspended = cv_suspended_time();

	while (!nfc->stop)
	{
		if (cv_suspended_time() > suspended + 1)
		{
			DEBUG_INFO1("NFC: system resumed");
			return;
		}

		r = cv_read(nfc, packet, &actual, CV_POLL_TIMEOUT);
		if (LIBUSB_ERROR_TIMEOUT == r)
			continue;
		if (r < 0)
		{
			DEBUG_INFO2("NFC read stopped: %s", libusb_error_name(r));
			return;
		}
		if (!is_keep_alive(packet, actual))
			DEBUG_XXD("NFC unsolicited: ", packet, actual);
	}
}

/* Change the readiness and make pcscd ask for the slot status again: the
 * reader may not notify any slot change by itself */
static void cv_set_ready(struct broadcom_cv_nfc *nfc, bool ready)
{
	nfc->ready = ready;
	InterruptStop(nfc->ccid_reader);
}

static void *cv_thread(void *arg)
{
	struct broadcom_cv_nfc *nfc = arg;
	int failures = 0;

	/* The controller has to be started again after a resume. So start
	 * again whenever reading stops, until the reader is closed or
	 * unplugged. */
	while (!nfc->stop && !*nfc->disconnected)
	{
		bool card_active = cv_card_active(nfc);

		if (card_active || cv_start(nfc))
		{
			DEBUG_INFO2("NFC started%s",
				card_active ? " (a card was active)" : "");
			failures = 0;
			cv_set_ready(nfc, true);
			cv_keep_reading(nfc);
			cv_set_ready(nfc, false);
		}
		else if (++failures >= CV_START_ATTEMPTS)
		{
			DEBUG_CRITICAL("NFC start-up failed, giving up");
			break;
		}
		else
			DEBUG_CRITICAL("NFC start-up failed");

		for (int i = 0; i < 10 && !nfc->stop; i++)
			usleep(100 * 1000);
	}

	return NULL;
}

static bool cv_find_endpoints(struct broadcom_cv_nfc *nfc)
{
	struct libusb_config_descriptor *config;
	libusb_device *dev = libusb_get_device(nfc->dev_handle);
	bool found = false;

	if (libusb_get_active_config_descriptor(dev, &config) < 0)
		return false;

	for (int i = 0; i < config->bNumInterfaces; i++)
	{
		const struct libusb_interface_descriptor *alt =
			config->interface[i].altsetting;

		if (alt->bInterfaceNumber != CV_NFC_INTERFACE
			|| alt->bInterfaceClass != LIBUSB_CLASS_VENDOR_SPEC)
			continue;

		nfc->bulk_in = nfc->bulk_out = 0;
		for (int e = 0; e < alt->bNumEndpoints; e++)
		{
			const struct libusb_endpoint_descriptor *ep = &alt->endpoint[e];

			if ((ep->bmAttributes & LIBUSB_TRANSFER_TYPE_MASK)
				!= LIBUSB_TRANSFER_TYPE_BULK)
				continue;
			if (ep->bEndpointAddress & LIBUSB_ENDPOINT_IN)
				nfc->bulk_in = ep->bEndpointAddress;
			else
				nfc->bulk_out = ep->bEndpointAddress;
		}
		found = nfc->bulk_in && nfc->bulk_out;
	}

	libusb_free_config_descriptor(config);
	return found;
}

void BroadcomCV_NfcStart(CcidDesc * ccid_reader)
{
	_usbDevice *usb_device = &ccid_reader->device;
	struct broadcom_cv_nfc *nfc;
	int r;

	/* only for the contactless reader */
	if (usb_device->interface != CV_CONTACTLESS_INTERFACE
		|| usb_device->broadcom_nfc)
		return;

	nfc = calloc(1, sizeof(*nfc));
	if (NULL == nfc)
		return;
	nfc->ccid_reader = ccid_reader;
	nfc->dev_handle = usb_device->dev_handle;
	nfc->disconnected = &usb_device->disconnected;

	if (!cv_find_endpoints(nfc))
	{
		DEBUG_INFO1("NFC interface not found");
		free(nfc);
		return;
	}

	/* fails if another program already drives the NFC controller */
	r = libusb_claim_interface(nfc->dev_handle, CV_NFC_INTERFACE);
	if (r < 0)
	{
		DEBUG_INFO2("Can't claim the NFC interface: %s",
			libusb_error_name(r));
		free(nfc);
		return;
	}

	if (pthread_create(&nfc->thread, NULL, cv_thread, nfc))
	{
		(void)libusb_release_interface(nfc->dev_handle, CV_NFC_INTERFACE);
		free(nfc);
		return;
	}

	usb_device->broadcom_nfc = nfc;
}

void BroadcomCV_NfcStop(CcidDesc * ccid_reader)
{
	_usbDevice *usb_device = &ccid_reader->device;
	struct broadcom_cv_nfc *nfc = usb_device->broadcom_nfc;

	if (NULL == nfc)
		return;

	nfc->stop = true;
	pthread_join(nfc->thread, NULL);
	(void)libusb_release_interface(nfc->dev_handle, CV_NFC_INTERFACE);
	free(nfc);
	usb_device->broadcom_nfc = NULL;
}

bool BroadcomCV_NfcReady(CcidDesc * ccid_reader)
{
	struct broadcom_cv_nfc *nfc = ccid_reader->device.broadcom_nfc;

	/* without our thread (another program drives the controller) the slot
	 * status is used as it is */
	return NULL == nfc || nfc->ready;
}
