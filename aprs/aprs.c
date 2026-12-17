/* Open-UV5R-Mini: APRS (ENABLE_APP_APRS, Sean asked 2026-11-27): MENU -> APPS -> APRS.
 *
 * While open, the selected side listens on the region's APRS frequency (144.390 MHz in the US, 144.800 in Europe,
 * 145.175 in Australia); the VFO is put back when it closes, and nothing is saved meanwhile (APP_HoldSaves).
 *
 *   Receive   as RECEIVE says (the settings' last row, kept in the app's own flash):
 *             CHIP  the BK4819's own FSK modem (radio/fskrx.c, experimental). On an NRFB radio it decodes few frames:
 *                   it syncs late and loses words (the system's docs/RE-NOTES.md, 2026-12-17).
 *             WIRE  the receive-audio wire (the system's docs/RX-WIRE.md, a hardware mod) and the system's software
 *                   demodulator (FSKRX_MODE_WIRE). The radio's own sound is decoded, so the squelch has to open and
 *                   the speaker plays the packets; the chip's volume setting sets the wire's level too. Tested on a
 *                   PC only. On a system without it the chip's modem runs: the list's top line says (CHIP), and
 *                   opening the app says why. So it does while another holds the wire, until it lets go. A radio
 *                   without the wire hears nothing this way.
 *             Heard stations are listed newest first: call, kind, distance (when both positions are known).
 *   Send      1 sends our position report now (radio/aprs.c, AFSK from the BK4819's tone generator: send_tones
 *             below, not RADIO_SendAfsk, see there), through the normal transmit checks (TX lock: only where the radio
 *             may transmit). With BEACON set, it is also sent every 10, 20 or 30 minutes while the app is open.
 *             SEND BY MODEM (0, or the settings) sends through the BK4819's own FFSK modem instead (radio/fsktx.h,
 *             SYS_FEATURE_FSKTX; a system that has it): experimental, never tried on a radio, and 1200/1800 Hz, not
 *             Bell 202's 1200/2200, so not every receiver decodes it. Not saved: it can be TONE again the next
 *             time the app opens.
 *   Settings  * : MENU picks a row, UP/DOWN change it (call sign, position and frequency are typed), MENU keeps it,
 *             EXIT puts it back. The frequency (typed in MHz; none: the region's) is kept in the app's own flash.
 *             The rows: call sign (keypad letters, ui/textentry.h: 2 = A B C 2 ..., F numbers), SSID, icon, latitude and longitude (typed DDMM.m, *
 *             flips N/S or E/W), the beacon time, how to send (TONE or MODEM) and how to receive (CHIP or WIRE). Kept
 *             with the radio's settings, but for SEND BY; the frequency and RECEIVE in the app's own flash.
 *
 *   Messages  2 : who to, the text, SEND, and the last messages to us. One to us opens by itself (unless something is being
 *             typed or set), MENU answers it. Numbered messages to us are acknowledged; ours carry a number, and the
 *             screen says when the other station has it. Kept while the radio is on.
 *
 *   Mode      MODULATION can be APRS (as the data band of bigger radios): the main screen's side then decodes APRS on its
 *             own frequency in the background, its sound off (but with RECEIVE WIRE: the wire needs the chip's
 *             sound). A station heard shows on the main screen's bottom for 8 s
 *             (call, distance and direction, or what it sent), a message to us with the envelope, and is acknowledged.
 *             The timed beacon goes out from there too. The list and the messages are here when the app is opened.
 *
 *   KISS      3 : the radio is a KISS TNC for a program on a computer (Xastir, YAAC, APRSIS32, aprs_radio.py ...), on the
 *             programming cable (app/serial.h: 115200 8N1). Each AX.25 frame the computer sends is checked and sent the
 *             way SEND BY says, once the cable and the channel are quiet; each frame heard goes to the computer. Only
 *             while this screen is open; EXIT (or the computer's KISS "return", C0 FF C0) ends it. Meanwhile the radio
 *             sends nothing of its own: no beacon, no acknowledgement (the computer's job), and a message to us is
 *             not opened. The frames wait in the scratch RAM, so another app running in the background is ended
 *             (SCRATCH_Get). Experimental, not tried on a radio.
 *
 * Timed beacons and acknowledgements wait until nobody else is on the channel (RADIO_Carrier).
 *
 * Keys on the list: UP/DOWN pick, MENU the station's details, 1 beacon, 2 messages, 3 KISS, 0 TONE or MODEM,
 * * settings, EXIT back. */
#include "app/userapp.h"
#define APP_MODE 1                       /* MODULATION: APRS (gAppMode) */
#include "app/app.h"
#include "app/appdata.h"
#include "app/keys.h"
#include "app/monitor.h"
#include "app/scratch.h"
#include "driver/bk4819.h"
#include "driver/st7735s.h"
#include "radio/aprs.h"
#include "radio/ax25.h"
#include "radio/fskrx.h"
#include "radio/radio.h"
#include "radio/txlock.h"
#include "ui/helper.h"
#include "ui/status.h"
#include "ui/textentry.h"
#include "ui/theme.h"

#define HEARD_N      6u                  /* 8 until 1.3: apps have 1536 bytes of RAM */
#define ROW_Y(r)     ((uint8_t)(26u + 11u * (r)))
#define SAY_MS       2500u
#define DUP_MS       30000u              /* the same packet again (digipeated) within this: counted, not listed */
#define PRE_FLAGS    36u                 /* 240 ms of flags before the frame */
#ifndef FSKRX_MODE_APRS
#define FSKRX_MODE_APRS 1u               /* older systems' headers: their mode 1 is FFSK 1200/2400 too */
#endif
#ifndef FSKRX_MODE_WIRE
#define FSKRX_MODE_WIRE 2u               /* the receive-audio wire (system 2026-12-17 on); older ones run the chip's
                                          * modem for it, or (mode & 1) their 1200/1800 profile: rx_start fixes that */
#endif

/* Headers without the modem's table (the site builds apps against the released system): its id, revision and layout
 * as module/feature.h and radio/fsktx.h have them, so a build from those headers still finds the table on a system
 * that has it, and gets NULL on one that doesn't. For trying it before the system's headers carry it; goes when they do. */
#ifndef SYS_FEATURE_FSKTX
#define SYS_FEATURE_FSKTX  12u
#define FSKTX_FEATURE_REV  1u
#define FSKTX_ORDER_AUTO   0xFFu
enum { FSKTX_NONE, FSKTX_OK, FSKTX_NO_DONE, FSKTX_SHORT, FSKTX_REFUSED };
typedef struct {
	uint16_t bytes, refills, ms;
	uint8_t  order, result;
} FskTxStat_t;
typedef struct {
	uint16_t size;
	uint16_t rev;
	bool (*send)(const uint8_t *frame, unsigned len, unsigned pre_flags, uint8_t order);
	const FskTxStat_t *(*stat)(void);
} FskTxFeature_t;
#endif

typedef struct {
	AprsHeard_t h;
	uint32_t    t;                       /* gAppsUptimeMs when last heard */
	uint8_t     count;
} Heard_t;

enum { V_LIST, V_DETAIL, V_MSG, V_READ, V_TYPE, V_SET, V_EDIT, V_KISS };   /* V_TYPE: a field of V_MSG */
enum { S_FREQ, S_CALL, S_SSID, S_ICON, S_LAT, S_LON, S_BEACON, S_TX, S_RX, S_N };
#define FREQ_KEY   0x46525031u          /* the tag of the kept frequency alone (1.8 and before) */
#define KEEP_KEY   0x46525032u          /* the tag of Kept_t (1.9): the app keeps one record, under one tag */
typedef struct {
	uint32_t freq;                       /* s_freq */
	uint32_t rx;                         /* s_rx (a word: no padding goes to the flash) */
} Kept_t;

static AprsConf_t s_c;
static uint32_t   s_freq;                /* 10 Hz units, 0: the region's */
static Kept_t     s_kept;                /* as the app's flash has it */
static uint8_t    s_rx;                  /* RECEIVE: 0 the chip's modem, 1 the wire */
static bool       s_rx_wait;             /* WIRE found the wire in use: taken once it is free (rx_retry) */
static uint8_t    s_old;                 /* a choice row's value before UP/DOWN, for EXIT */
static Vfo_t      s_vfo_was;
static Heard_t    s_heard[HEARD_N];
static uint8_t    s_n, s_sel, s_view, s_row;
static uint8_t    s_tx;                 /* how to send: 0 the tone generator (Bell 202), 1 the FSK modem */
static uint8_t    s_pre = PRE_FLAGS;    /* flags before a frame: PRE_FLAGS, or in KISS the computer's TXDELAY */
static bool       s_redraw;
static uint8_t    s_drawn = 0xFF;        /* the view drawn last: another one needs the whole screen */
static char       s_say[22];
static uint16_t   s_say_ms, s_stat_ms;
static uint32_t   s_beacon_ms;           /* until the next timed beacon */
static uint32_t s_last;                  /* gAppsUptimeMs when the timers last ran */
static bool     s_vmode;                 /* running as the main screen's mode (gAppMode) */
/* editing a text row */
static char       s_ed[8];
static uint8_t    s_ed_n;
static bool       s_ed_neg;
static TextEntry_t s_te;                 /* the call sign being typed, or a message */

/* messages (as TA1JS's UV-K5 firmware does them): one being written, the last ones to us */
#define INBOX_N  2u
#define TEXT_N   40u
#define ACK_MS   700u                    /* the other station's receiver needs a moment after its own transmission */
typedef struct {
	char     from[10], text[68], seq[6];
	uint32_t t;
	bool     read;
} Msg_t;
static Msg_t    s_in[INBOX_N];           /* newest first */
static uint8_t  s_in_n, s_read, s_mrow;  /* the one shown; the row: 0 TO, 1 TEXT, 2 SEND, then the messages */
static char     s_to[10], s_text[TEXT_N + 1u], s_typed[TEXT_N + 1u];
static uint8_t  s_m_seq, s_m_acked;      /* the number of the message sent; 0 not sent, 1 sent, 2 acknowledged, 3 rejected */
static bool     s_m_new = true;          /* changed since it was sent */
static char     s_ack_to[10], s_ack_seq[6];
static uint16_t s_ack_ms;                /* until an acknowledgement goes out; 0 = none waits */

/* KISS (3): a TNC for a computer on the cable. The frames wait in the scratch RAM (SCRATCH_Get, 16 KB, the open app's),
 * each with its FCS, which is checked again just before it is sent: should anything else have written there, the frame
 * is dropped, not sent. Here only the counts and the parser's state. */
#define KISS_FEND      0xC0u
#define KISS_FESC      0xDBu
#define KISS_TFEND     0xDCu
#define KISS_TFESC     0xDDu
#define KISS_QN        16u               /* frames waiting to be sent */
#define KISS_QUIET_MS  500u              /* the cable quiet this long before the radio keys: the system's guard (app/
                                         * serialguard.h) holds 500 ms after "!" and two letters, as an APRS position has */
#define KISS_CLAIM_MS  1000u             /* how often a cable taken by programming is asked for again */
#define KISS_MIN       15u               /* two addresses and the control byte */
typedef struct {
	uint16_t n;                          /* bytes, FCS included */
	uint8_t  f[AX25_MAX_FRAME];
} KissFrame_t;
typedef struct {
	KissFrame_t q[KISS_QN];              /* a ring: s_k_at is the oldest, s_k_n of them */
	uint8_t     in[AX25_MAX_FRAME];      /* the frame coming from the computer, unescaped */
	uint8_t     out[2u * AX25_MAX_FRAME + 4u];   /* a frame heard, escaped for the computer; AX25_ToText's text too */
} Kiss_t;
enum { K_HUNT, K_CMD, K_DATA, K_ESC };   /* before the first FEND; the command byte; the frame; after FESC */
static Kiss_t     *s_k;                  /* in the scratch RAM while KISS runs, else 0 */
static uint16_t    s_k_in, s_k_wait, s_k_claim;   /* bytes in s_k->in; ms until the next try to send, to ask for the cable */
static uint8_t     s_k_state, s_k_cmd, s_k_at, s_k_n;
static uint8_t     s_k_p, s_k_slot;      /* KISS P (0-255) and SLOTTIME (10 ms), from the computer */
static uint32_t    s_k_byte, s_k_rand;   /* gAppsUptimeMs of the last byte from the computer; p-persistence's dice */
static uint16_t    s_k_from, s_k_sent, s_k_lost, s_k_heard, s_k_to;   /* frames since KISS started */
static const char *s_k_why;              /* why the last frame was lost, or 0 */

static uint32_t aprs_freq(void)          /* 10 Hz units */
{
	if (s_freq)
		return s_freq;
	switch (TXLOCK_Region()) {
	case REGION_US: return 14439000u;
	case REGION_AU: return 14517500u;
	default:        return 14480000u;
	}
}

static const StorageFeature_t *store(void)
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, APPDATA_FEATURE_REV);

	return st && st->size >= sizeof *st ? st : 0;
}

/* the frequency and RECEIVE from the app's flash; 1.8 and before kept the frequency alone */
static void load_kept(void)
{
	const StorageFeature_t *st = store();
	Kept_t k = { 0, 0 };

	if (st && st->load(KEEP_KEY, &k, sizeof k) != sizeof k) {
		k.rx = 0;
		if (st->load(FREQ_KEY, &k.freq, sizeof k.freq) != sizeof k.freq)
			k.freq = 0;
	}
	k.rx &= 1u;
	s_kept = k;
	s_freq = k.freq;
	s_rx = (uint8_t)k.rx;
}

/* the receiver runs on the wire now */
static bool on_wire(void) { return FSKRX_Stat()->mode == FSKRX_MODE_WIRE; }

/* The FSK modem's transmitter: 0 on a system without it (its headers have no SYS_FEATURE_FSKTX, or its table) */
#ifdef SYS_FEATURE_FSKTX
static const FskTxFeature_t *modem(void)
{
	const FskTxFeature_t *f = (const FskTxFeature_t *)SYS_Feature(SYS_FEATURE_FSKTX, FSKTX_FEATURE_REV);

	return f && f->size >= sizeof *f ? f : 0;
}
#endif

static bool have_modem(void)
{
#ifdef SYS_FEATURE_FSKTX
	return modem() != 0;
#else
	return false;
#endif
}

static bool miles(void) { return TXLOCK_Region() == REGION_US; }

static uint32_t every_ms(void) { return (uint32_t)s_c.every * 600000u; }

static bool have_pos(void) { return s_c.lat || s_c.lon; }

static bool same(const char *a, const char *b)
{
	while (*a && *a == *b)
		a++, b++;
	return *a == *b;
}

static unsigned unread(void)
{
	unsigned n = 0;
	for (unsigned i = 0; i < s_in_n; i++)
		n += !s_in[i].read;
	return n;
}

static bool for_me(const AprsHeard_t *h)  /* kind "MSG ME" */
{
	return h->kind[0] == 'M' && h->kind[1] == 'S' && h->kind[4] == 'M';
}

static void say(const char *t)
{
	unsigned i = 0;

	if (s_vmode) {                        /* as a mode: on the main screen */
		APP_ModeSay(t, COLOR_WARN);
		return;
	}
	while (t[i] && i < sizeof s_say - 1u) {
		s_say[i] = t[i];
		i++;
	}
	s_say[i] = 0;
	s_say_ms = SAY_MS;
	s_redraw = true;
}

static char *put(char *o, const char *s) { while (*s) *o++ = *s++; *o = 0; return o; }

static char *pad(char *o, char *start, unsigned w) { while ((unsigned)(o - start) < w) *o++ = ' '; *o = 0; return o; }

/* "12.3" / "123" tenths of km or mi */
static char *dist_text(char *o, uint32_t d)
{
	if (d < 1000u) {
		o = APPS_PutInt(o, (int)(d / 10u));
		*o++ = '.';
		*o++ = (char)('0' + d % 10u);
		*o = 0;
		return o;
	}
	return APPS_PutInt(o, (int)(d / 10u > 9999u ? 9999u : d / 10u));
}

static char *age_text(char *o, uint32_t ms)
{
	uint32_t s = ms / 1000u;
	if (s < 60u) { o = APPS_PutInt(o, (int)s); *o++ = 'S'; }
	else if (s < 3600u) { o = APPS_PutInt(o, (int)(s / 60u)); *o++ = 'M'; }
	else { o = APPS_PutInt(o, (int)(s / 3600u)); *o++ = 'H'; }
	*o = 0;
	return o;
}

/* ------------------------------------------------------------------ drawing */
static void line(uint8_t y, const char *t, uint16_t fg)
{
	UI_PrintPadded(t, 2, y, fg, COLOR_BG, 21);
}

static void bottom(const char *hint)
{
	line(118, s_say_ms ? s_say : hint, s_say_ms ? COLOR_WARN : COLOR_DIM);
}

static void title(void)
{
	char f[12];

	APPS_FormatMhz(f, aprs_freq());
	UI_TitleBar(s_view == V_KISS ? "APRS KISS" : s_view >= V_SET ? "APRS SET" : s_view >= V_MSG ? "APRS MESSAGE" : "APRS",
	            s_view >= V_MSG && s_view < V_SET ? "" : f);
}

/* The list: how many were heard, then a row each: call, what it sent, how far (or how long ago).
 * The row UP/DOWN are on is filled. */
#define LIST_Y(r)   ((uint8_t)(30u + 12u * (r)))

static void draw_list(void)
{
	char b[24], *o;

	if (!s_n)
		o = put(b, "LISTENING");
	else
		o = put(APPS_PutInt(b, s_n), s_n == 1u ? " STATION" : " STATIONS");
	if (s_rx)                             /* RECEIVE WIRE: what runs, the wire or (in its place) the chip's modem */
		put(o, on_wire() ? " (WIRE)" : " (CHIP)");
	UI_PrintPadded(b, 4, 16, COLOR_RX, COLOR_BG, 20);
	ST7735S_FillRect(0, 27, LCD_WIDTH, 1, COLOR_FAINT);
	for (unsigned r = 0; r < HEARD_N; r++) {
		bool on = r < s_n && r == s_sel;
		uint16_t bg = on ? COLOR_ACCENT : COLOR_BG;
		const Heard_t *e = &s_heard[r];

		for (o = b; o < b + 21; o++)
			*o = ' ';
		b[21] = 0;
		if (r < s_n) {
			char v[12];
			unsigned n = 0;

			for (unsigned k = 0; k < 9u && e->h.from[k]; k++)
				b[k] = e->h.from[k];
			for (unsigned k = 0; k < 5u && e->h.kind[k]; k++)
				b[10u + k] = e->h.kind[k];
			if (e->h.has_pos && have_pos()) {
				o = dist_text(v, APRS_Distance(s_c.lat, s_c.lon, e->h.lat, e->h.lon, miles(), 0));
				put(o, miles() ? "MI" : "KM");
			} else
				age_text(v, gAppsUptimeMs - e->t);
			while (v[n])
				n++;
			for (unsigned k = 0; k < n && k < 6u; k++)    /* at the right */
				b[21u - n + k] = v[k];
		}
		ST7735S_FillRect(0, LIST_Y(r), LCD_WIDTH, 2, bg);
		ST7735S_FillRect(0, (uint8_t)(LIST_Y(r) + 2u), 2, 9, bg);
		UI_PrintPadded(b, 2, (uint8_t)(LIST_Y(r) + 2u),
		               on ? COLOR_TEXT : r < s_n && for_me(&e->h) ? COLOR_WARN : COLOR_TEXT, bg, 21);
		ST7735S_FillRect(0, (uint8_t)(LIST_Y(r) + 9u), LCD_WIDTH, 2, bg);
	}
	if (unread()) {
		put(APPS_PutInt(put(b, "2: "), (int)unread()), " NEW MESSAGE");
		bottom(b);
	} else {
		APRS_CallText(b, &s_c);
		bottom(b);
	}
}

static void text_rows(const char *t, unsigned r, uint16_t fg);

static void draw_detail(void)
{
	const Heard_t *e = &s_heard[s_sel];
	char b[24], *o;
	const char *t = e->h.text;

	o = put(b, e->h.from);
	*o++ = ' ';
	o = age_text(o, gAppsUptimeMs - e->t);
	o = put(o, " AGO");
	if (e->count > 1u) {
		o = put(o, " X");
		APPS_PutInt(o, e->count);
	}
	line(15, b, COLOR_TEXT);
	o = put(b, e->h.kind);
	if (e->h.sym) {
		o = put(o, " ICON ");
		*o++ = e->h.sym_table;
		*o++ = e->h.sym;
		*o = 0;
	}
	line(ROW_Y(0), b, COLOR_INFO);
	if (e->h.has_pos) {
		o = put(b, "LAT ");
		APRS_LatText(o, e->h.lat);
		line(ROW_Y(1), b, COLOR_TEXT);
		o = put(b, "LON ");
		APRS_LonText(o, e->h.lon);
		line(ROW_Y(2), b, COLOR_TEXT);
		if (have_pos()) {
			uint16_t brg;
			uint32_t d = APRS_Distance(s_c.lat, s_c.lon, e->h.lat, e->h.lon, miles(), &brg);
			o = dist_text(b, d);
			o = put(o, miles() ? " MI  BRG " : " KM  BRG ");
			APPS_PutInt(o, brg);
			line(ROW_Y(3), b, COLOR_TEXT);
		} else
			line(ROW_Y(3), "", COLOR_TEXT);
	} else
		for (unsigned r = 1; r < 4; r++)
			line(ROW_Y(r), "", COLOR_TEXT);
	text_rows(t, 4, COLOR_DIM);
	bottom("EXIT BACK  2 MESSAGE");
}

/* text over lines from row r on; the rest of them to row 7 blank */
static void text_rows(const char *t, unsigned r, uint16_t fg)
{
	char b[24];

	for (; r < 8u; r++) {
		unsigned k = 0;
		while (*t && k < 21u)
			b[k++] = *t++;
		b[k] = 0;
		line(ROW_Y(r), b, fg);
	}
}

static void draw_msg(void)
{
	static const char *const STATE[4] = { "", "SENT, NO ANSWER YET", "IT WAS RECEIVED", "IT WAS REFUSED" };
	char b[24], *o;

	line(15, STATE[s_m_acked], s_m_acked == 2u ? COLOR_INFO : COLOR_DIM);
	o = put(b, "TO   ");
	if (s_view == V_TYPE && s_mrow == 0)
		TEXT_Line(&s_te, o, 12);
	else
		put(o, s_to[0] ? s_to : "-");
	line(ROW_Y(0), b, s_mrow == 0 ? (s_view == V_TYPE ? COLOR_WARN : COLOR_ACCENT) : COLOR_TEXT);
	o = put(b, "TEXT ");
	if (s_view == V_TYPE && s_mrow == 1)
		TEXT_Line(&s_te, o, 16);
	else {
		unsigned n = 0;
		while (s_text[n])
			n++;
		put(o, n ? s_text + (n > 16u ? n - 16u : 0u) : "-");
	}
	line(ROW_Y(1), b, s_mrow == 1 ? (s_view == V_TYPE ? COLOR_WARN : COLOR_ACCENT) : COLOR_TEXT);
	line(ROW_Y(2), "SEND", s_mrow == 2 ? COLOR_ACCENT : COLOR_TEXT);
	line(ROW_Y(3), s_in_n ? "RECEIVED" : "NOTHING RECEIVED", COLOR_DIM);
	for (unsigned i = 0; i < 4u; i++) {
		b[0] = 0;
		if (i < s_in_n) {
			unsigned k;
			const char *t = s_in[i].text;
			o = put(b, s_in[i].from);
			*o++ = ' ';
			for (k = (unsigned)(o - b); k < 21u && *t; k++)
				b[k] = *t++;
			b[k] = 0;
		}
		line(ROW_Y(4u + i), b, s_mrow == 3u + i && i < s_in_n ? COLOR_ACCENT : i < s_in_n && !s_in[i].read ? COLOR_WARN : COLOR_TEXT);
	}
	if (s_view == V_TYPE) {
		o = put(b, TEXT_ModeName(&s_te));
		put(o, " F  * DEL  MENU OK");
		bottom(b);
	} else
		bottom(s_mrow == 2 ? "MENU SEND  EXIT BACK" : s_mrow > 2 ? "MENU READ  EXIT BACK" : "MENU EDIT  EXIT BACK");
}

static void draw_read(void)
{
	const Msg_t *m = &s_in[s_read];
	char b[24], *o = put(b, m->from);

	*o++ = ' ';
	put(age_text(o, gAppsUptimeMs - m->t), " AGO");
	line(15, b, COLOR_INFO);
	line(ROW_Y(0), "", COLOR_TEXT);
	text_rows(m->text, 1, COLOR_TEXT);
	bottom("MENU ANSWER EXIT BACK");
}

static const char *const TX_NAME[2] = { "TONE", "MODEM" };
static const char *const RX_NAME[2] = { "CHIP", "WIRE" };
static const char *const EVERY_NAME[4] = { "OFF", "10 MIN", "20 MIN", "30 MIN" };

static void set_value(char *o, unsigned row)
{
	switch (row) {
	case S_FREQ:
		APPS_FormatMhz(o, aprs_freq());
		while (*o == ' ' || (*o && o[1]))
			o++;
		if (!s_freq)
			put(o + 1, " AUTO");
		break;
	case S_CALL:   put(o, s_c.call[0] ? s_c.call : "NOT SET"); break;
	case S_SSID:   APPS_PutInt(o, s_c.ssid); break;
	case S_ICON:   put(o, APRS_IconName(s_c.icon)); break;
	case S_LAT:    APRS_LatText(o, s_c.lat); break;
	case S_LON:    APRS_LonText(o, s_c.lon); break;
	case S_BEACON: put(o, EVERY_NAME[s_c.every & 3u]); break;
	case S_RX:     put(o, RX_NAME[s_rx & 1u]); break;
	default:       put(o, TX_NAME[s_tx & 1u]); break;
	}
}

/* the row being typed: "41 42.8_ N" */
static void edit_value(char *o, unsigned row)
{
	if (row == S_CALL) {
		TEXT_Line(&s_te, o, 7);
		while (*o)
			o++;
		*o++ = ' ';
		for (const char *m = TEXT_ModeName(&s_te); *m; )
			*o++ = *m++;
		*o = 0;
		return;
	}
	if (row == S_FREQ) {                 /* "144.3__" */
		for (unsigned k = 0; k < 6u; k++) {
			if (k == 3u)
				*o++ = '.';
			*o++ = k < s_ed_n ? s_ed[k] : '_';
		}
		*o = 0;
		return;
	}
	if (row != S_LAT && row != S_LON) {  /* a choice: UP/DOWN change it */
		set_value(o, row);
		return;
	}
	{
		unsigned dd = row == S_LAT ? 2u : 3u;
		for (unsigned k = 0; k < dd + 3u; k++) {
			if (k == dd || k == dd + 2u)
				*o++ = k == dd ? ' ' : '.';
			*o++ = k < s_ed_n ? s_ed[k] : '_';
		}
		*o++ = ' ';
		*o++ = row == S_LAT ? (s_ed_neg ? 'S' : 'N') : (s_ed_neg ? 'W' : 'E');
		*o = 0;
	}
}

static void draw_set(void)
{
	static const char *const LABEL[S_N] = { "FREQ", "CALL", "SSID", "ICON", "LAT", "LON", "BEACON", "SEND BY",
	                                        "RECEIVE" };

	for (unsigned r = 0; r < S_N; r++) {
		char b[24], *o = put(b, LABEL[r]);
		uint16_t bg = r != s_row ? COLOR_BG : s_view == V_EDIT ? COLOR_WARN : COLOR_ACCENT;
		uint16_t fg = r == s_row && s_view == V_EDIT ? COLOR_BG : COLOR_TEXT;
		uint8_t y = (uint8_t)(15u + 11u * r);   /* 9 rows above the hint (y 118) */

		o = pad(o, b, 8);
		if (s_view == V_EDIT && r == s_row)
			edit_value(o, r);
		else
			set_value(o, r);
		ST7735S_FillRect(0, y, LCD_WIDTH, 11, bg);
		UI_PrintString(b, 2, (uint8_t)(y + 2u), fg, bg, 1);
	}
	if (s_view != V_EDIT)
		bottom("MENU PICK  EXIT DONE");
	else if (s_row == S_CALL)
		bottom("F 123/ABC * DEL MENU");
	else if (s_row == S_FREQ || s_row == S_LAT || s_row == S_LON)
		bottom("TYPE, THEN MENU");
	else
		bottom("UP/DN, THEN MENU");
}

/* KISS: the counts, how it sends, and why the last frame was lost */
static void draw_kiss(void)
{
	char b[24], *o;

	line(16, "PC ON CABLE 115200", COLOR_RX);
	ST7735S_FillRect(0, 27, LCD_WIDTH, 1, COLOR_FAINT);
	put(put(b, "SEND BY "), s_tx ? "MODEM (TEST)" : "TONE");
	line(32, b, COLOR_TEXT);
	o = APPS_PutInt(put(b, "FROM PC "), s_k_from);
	APPS_PutInt(put(pad(o, b, 11), "SENT "), s_k_sent);
	line(46, b, COLOR_TEXT);
	o = APPS_PutInt(put(b, "WAITING "), s_k_n);
	APPS_PutInt(put(pad(o, b, 11), "LOST "), s_k_lost);
	line(58, b, s_k_lost ? COLOR_WARN : COLOR_TEXT);
	o = APPS_PutInt(put(b, "HEARD   "), s_k_heard);
	APPS_PutInt(put(pad(o, b, 11), "TO PC "), s_k_to);
	line(70, b, COLOR_TEXT);
	line(88, s_k_why ? s_k_why : "", COLOR_WARN);
	line(100, on_wire() ? "RECEIVE BY WIRE" : "RECEIVE BY CHIP", COLOR_TEXT);
	bottom("0 TONE/MODEM EXIT END");
}

static void draw(bool full)
{
	if (full) {                           /* the screen it opens on (the menu) is still there: clear it */
		ST7735S_FillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, COLOR_BG);
		title();
	}
	if (s_view == V_LIST)
		draw_list();
	else if (s_view == V_DETAIL)
		draw_detail();
	else if (s_view == V_MSG || s_view == V_TYPE)
		draw_msg();
	else if (s_view == V_READ)
		draw_read();
	else if (s_view == V_KISS)
		draw_kiss();
	else
		draw_set();
}

/* ------------------------------------------------------------------ sending */
/* MODEM: through the chip's FSK modem, while transmitting. False if it was refused before anything went out (the tone
 * generator sends it then); *done says so when the modem stopped early or never said it was done. */
static bool send_modem(const uint8_t *f, unsigned n, const char **done)
{
#ifdef SYS_FEATURE_FSKTX
	const FskTxFeature_t *m = modem();

	if (!m)
		return false;
	(void)m->send(f, n, s_pre, FSKTX_ORDER_AUTO);
	switch (m->stat()->result) {
	case FSKTX_OK:
		return true;
	case FSKTX_NO_DONE:
		if (*done)
			*done = "MODEM: NO TX DONE";
		return true;
	case FSKTX_SHORT:
		if (*done)
			*done = "MODEM: CUT SHORT";
		return true;
	default:
		return false;
	}
#else
	(void)f;
	(void)n;
	(void)done;
	return false;
#endif
}

/* TONE: Bell 202 from the tone generator, set up as the 1750 Hz key sets it (RADIO_TxTone without the local monitor),
 * then tone 1's frequency (REG_71) at each bit, 1200 or 2200 Hz, 1200 bits a second on the system's timer: what
 * RADIO_SendAfsk does, but for one thing. RADIO_SendAfsk asks for the monitor, and the monitor's REG_30 rewrite left a
 * silent carrier: on an NRFB V0.05 radio (2026-12-16) APRS sent that way was not heard at all, nor DTMF with SIDETONE
 * on KEYS, while DTMF and 1750 Hz with it OFF were heard. Without the monitor the microphone stays on (REG_30 as the
 * PTT sets it): a cable in the jack cuts it off, so in KISS nothing else gets in.
 * The bits as radio/ax25.c AX25_TxNext makes them (not exported to apps): pre flags, the frame (its FCS last) LSB
 * first with a 0 after five 1s, 3 flags; NRZI, a 0 changes the tone. */
#define TONE_WORD(hz) ((uint16_t)(((uint32_t)(hz) * 1032444u + 50000u) / 100000u))   /* driver/bk4819.c BK4819_ToneWord */

static unsigned tone_bits(const uint8_t *f, unsigned n, unsigned pre, void (*bit)(bool mark, void *c), void *c)
{
	bool level = true;
	unsigned k = 0, ones = 0;            /* 1s in a row, across bytes */

	for (unsigned i = 0; i < pre + n + 3u; i++) {
		bool flag = i < pre || i >= pre + n;
		uint8_t b = flag ? 0x7Eu : f[i - pre];

		if (flag)
			ones = 0;
		for (unsigned j = 0; j < 8u; j++) {
			bool one = b >> j & 1u;

			if (!one)
				level = !level;
			bit(level, c);
			k++;
			if (!flag && (one ? ++ones == 5u : (ones = 0, false))) {
				level = !level;              /* the stuffed 0 */
				bit(level, c);
				k++;
				ones = 0;
			}
		}
	}
	return k;
}

typedef struct {
	uint32_t t0, k, per8;                /* start, bits so far, ticks of 8 bits / 150 = one bit */
} ToneClock_t;

static void tone_bit(bool mark, void *c)
{
	ToneClock_t *t = c;

	BK4819_WriteRegister(BK4819_REG_71, mark ? TONE_WORD(1200) : TONE_WORD(2200));
	t->k++;
	while (SYSTEM_Raw() - t->t0 < t->k * t->per8 / 150u)    /* k / 1200 s, no 64-bit division */
		;
	if (!(t->k & 63u))
		SYSTEM_WatchdogClear();
}

/* while transmitting; false: the tone generator was refused (not transmitting) */
static bool send_tones(const uint8_t *f, unsigned n, unsigned pre)
{
	ToneClock_t t = { 0, 0, SYSTEM_TicksPerSec() / 8u };

	if (!RADIO_TxTone(17, false))         /* tone 1 on, at 1000 Hz for now; REG_72 (tone 2) 0 */
		return false;
	t.t0 = SYSTEM_Raw();
	(void)tone_bits(f, n, pre ? pre : 1u, tone_bit, &t);
	RADIO_TxToneOff();
	return true;
}

/* The receiver, the way RECEIVE says. WIRE on a system without it: one that runs the chip's modem for any mode is
 * left so; one that took 2 as its 1200/1800 profile (mode & 1, before PR 103) gets the APRS profile. tell: say why
 * the chip's modem runs for WIRE. */
static void rx_start(bool tell)
{
	s_rx_wait = false;
	FSKRX_Start(s_rx ? FSKRX_MODE_WIRE : FSKRX_MODE_APRS);
	if (!s_rx || on_wire())
		return;
	if (FSKRX_Stat()->mode != FSKRX_MODE_APRS)
		FSKRX_Start(FSKRX_MODE_APRS);
	s_rx_wait = WIRE_On();               /* another holds it (AUDIO LINK lets go once an app is open) */
	if (tell)
		say(s_rx_wait ? "WIRE IN USE: CHIP" : "WIRE: NEWER SYSTEM");
}

/* every tick: WIRE, the chip's modem in its place while the wire was in use, and the wire free now */
static void rx_retry(void)
{
	if (s_rx_wait && !WIRE_On())
		rx_start(false);
}

/* SEND BY: the other way. False, and it says why, when this system has no modem transmitter. */
static bool tx_toggle(void)
{
	if (!s_tx && !have_modem()) {
		say("MODEM: NEWER SYSTEM");
		return false;
	}
	s_tx ^= 1u;
	return true;
}

/* on the air now, through the usual transmit checks; done: what to say then (0: nothing, nor why not) */
static bool tx_frame(const uint8_t *f, unsigned n, const char *done)
{
	uint16_t tone = gVfo.tx_tone;        /* as a mode: the side's own VFO, but no tone or PTT ID over the packet */
	uint8_t  pid = gVfo.ptt_id;
	bool ok;

	FSKRX_Stop();
	gVfo.tx_tone = 0;
	gVfo.ptt_id = 0;
	ok = RADIO_StartTx();
	if (ok) {
		if (!s_vmode)
			line(118, s_tx ? "SENDING (MODEM)..." : "SENDING...", COLOR_TX);
		if (!s_tx || !send_modem(f, n, &done))
			(void)send_tones(f, n, s_pre);
		RADIO_EndTx();
	}
	gVfo.tx_tone = tone;
	gVfo.ptt_id = pid;
	rx_start(false);
	if (!ok) {
		const char *why = RADIO_TxRefusal();
		if (done)
			say(why ? why : "TX REFUSED");
		return false;
	}
	if (done)
		say(done);
	s_redraw = true;
	return true;
}

static void send_beacon(void)
{
	uint8_t f[128];
	unsigned n = APRS_BuildBeacon(&s_c, f, sizeof f);

	s_beacon_ms = every_ms();
	if (!n)
		say("NO CALL SIGN SET");
	else
		tx_frame(f, n, "BEACON SENT");
}

/* The message. A new one gets the next number; the same one again keeps it, so the other station knows it already. */
static void send_message(void)
{
	uint8_t f[160];
	unsigned n;
	char seq[3];

	if (s_m_new || !s_m_seq) {
		s_m_new = false;
		s_m_acked = 0;
		s_m_seq = (uint8_t)(s_m_seq % 99u + 1u);
	}
	seq[0] = (char)('0' + s_m_seq / 10u);
	seq[1] = (char)('0' + s_m_seq % 10u);
	seq[2] = 0;
	n = APRS_BuildMessage(&s_c, s_to, s_text, seq, f, sizeof f);
	if (!n)
		say(!s_c.call[0] ? "NO CALL SIGN SET" : !s_text[0] ? "NO TEXT" : "NOT A CALL SIGN");
	else if (tx_frame(f, n, "SENT"))
		s_m_acked = 1;
}

static void send_ack(void)
{
	uint8_t f[160];
	char t[10], *o = put(t, "ack");
	unsigned n;

	put(o, s_ack_seq);
	n = APRS_BuildMessage(&s_c, s_ack_to, t, "", f, sizeof f);
	if (n)
		tx_frame(f, n, 0);
}

/* ------------------------------------------------------------------ messages */
/* ------------------------------------------------------------------ KISS */
static const SerialFeature_t *cable(void)
{
	const SerialFeature_t *c = (const SerialFeature_t *)SYS_Feature(SYS_FEATURE_SERIAL, SERIAL_FEATURE_REV);

	return c && c->size >= sizeof *c ? c : 0;
}

static uint16_t fcs(const uint8_t *p, unsigned n)   /* AX.25's (the system's AX25_Fcs is not an app's) */
{
	uint16_t c = 0xFFFFu;

	while (n--) {
		c ^= *p++;
		for (unsigned k = 0; k < 8u; k++)
			c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
	}
	return (uint16_t)~c;
}

static void kiss_lost(const char *why)
{
	s_k_lost++;
	s_k_why = why;
	s_redraw = true;
}

static void kiss_start(void)
{
	const SerialFeature_t *c = cable();
	uint32_t len = 0;
	uint8_t *m;

	if (!c) {
		say("KISS: NEWER SYSTEM");
		return;
	}
	if (!c->claim()) {
		say("KISS: CABLE IN USE");
		return;
	}
	m = SCRATCH_Get(&len);
	if (!m || len < sizeof(Kiss_t)) {
		c->release();
		say("KISS: NO ROOM");
		return;
	}
	s_k = (Kiss_t *)(void *)m;
	s_k_state = K_HUNT;
	s_k_in = s_k_wait = s_k_claim = 0;
	s_k_at = s_k_n = 0;
	s_k_p = 63u;                         /* the usual defaults, until the computer sets its own */
	s_k_slot = 10u;
	s_pre = PRE_FLAGS;
	s_k_from = s_k_sent = s_k_lost = s_k_heard = s_k_to = 0;
	s_k_why = 0;
	s_k_byte = gAppsUptimeMs;
	s_k_rand = gAppsUptimeMs | 1u;
	s_ack_ms = 0;                        /* acknowledgements are the computer's now */
	s_view = V_KISS;
}

/* why: what to say (0: nothing). The frames still waiting are dropped. */
static void kiss_end(const char *why)
{
	const SerialFeature_t *c = cable();

	if (!s_k)
		return;
	if (c)
		c->release();
	s_k = 0;
	s_k_n = 0;
	s_pre = PRE_FLAGS;
	s_view = V_LIST;
	s_sel = 0;
	if (why)
		say(why);
	s_redraw = true;
}

/* A whole frame from the computer, after its closing FEND */
static void kiss_frame(void)
{
	unsigned n = s_k_in;
	KissFrame_t *q;
	uint16_t c;

	if (s_k_cmd == 0xFFu) {              /* KISS "return": the computer is done */
		kiss_end("KISS ENDED BY THE PC");
		return;
	}
	switch (s_k_cmd & 0x0Fu) {           /* the port (high nibble) is not looked at: one radio, one channel */
	case 0:                              /* data */
		break;
	case 1:                              /* TXDELAY, 10 ms each; a flag is 6.7 ms */
		if (n)
			s_pre = (uint8_t)(s_k->in[0] < 6u ? 8u : s_k->in[0] > 100u ? 150u : s_k->in[0] * 3u / 2u);
		return;
	case 2:                              /* P */
		if (n)
			s_k_p = s_k->in[0];
		return;
	case 3:                              /* SLOTTIME */
		if (n)
			s_k_slot = s_k->in[0];
		return;
	default:                             /* TXTAIL, FULLDUPLEX, SETHARDWARE: nothing here to set */
		return;
	}
	s_k_from++;
	if (n < KISS_MIN || n > AX25_MAX_FRAME - 2u || !AX25_ToText(s_k->in, n, (char *)s_k->out, sizeof s_k->out)) {
		kiss_lost("NOT AN AX.25 FRAME");
		return;
	}
	if (s_k_n >= KISS_QN) {
		kiss_lost("TOO MANY WAITING");
		return;
	}
	q = &s_k->q[(s_k_at + s_k_n) % KISS_QN];
	for (unsigned i = 0; i < n; i++)
		q->f[i] = s_k->in[i];
	c = fcs(q->f, n);
	q->f[n] = (uint8_t)c;
	q->f[n + 1u] = (uint8_t)(c >> 8);
	q->n = (uint16_t)(n + 2u);
	s_k_n++;
	s_redraw = true;
}

static void kiss_byte(uint8_t b)
{
	if (b == KISS_FEND) {
		if (s_k_state == K_DATA || s_k_state == K_ESC)
			kiss_frame();
		s_k_state = K_CMD;               /* FEND FEND: still waiting for the command byte */
		s_k_in = 0;
		return;
	}
	switch (s_k_state) {
	case K_HUNT:                         /* before the first FEND: not a frame's */
		return;
	case K_CMD:
		s_k_cmd = b;
		s_k_state = K_DATA;
		return;
	case K_ESC:
		s_k_state = K_DATA;
		b = b == KISS_TFEND ? KISS_FEND : b == KISS_TFESC ? KISS_FESC : b;
		break;
	default:
		if (b == KISS_FESC) {
			s_k_state = K_ESC;
			return;
		}
	}
	if (s_k_in < AX25_MAX_FRAME)         /* longer: kept at this, and refused as too long */
		s_k->in[s_k_in++] = b;
}

/* A frame heard (FCS left off), to the computer */
static void kiss_to_pc(const uint8_t *f, unsigned n)
{
	const SerialFeature_t *c = cable();
	uint8_t *o = s_k->out;

	s_k_heard++;
	if (n > AX25_MAX_FRAME)
		return;
	*o++ = KISS_FEND;
	*o++ = 0;                            /* data, port 0 */
	for (unsigned i = 0; i < n; i++) {
		if (f[i] == KISS_FEND || f[i] == KISS_FESC) {
			*o++ = KISS_FESC;
			*o++ = f[i] == KISS_FEND ? KISS_TFEND : KISS_TFESC;
		} else
			*o++ = f[i];
	}
	*o++ = KISS_FEND;
	if (c && c->write(s_k->out, (uint16_t)(o - s_k->out)))
		s_k_to++;
	else
		kiss_lost("CABLE TAKEN: NOT TO PC");
	s_redraw = true;
}

/* The oldest frame waiting, once the cable has been quiet KISS_QUIET_MS (nothing comes in while the radio sends), the
 * channel is free and p-persistence says so; refused or spoiled: dropped, and why is on the screen */
static void kiss_send(void)
{
	KissFrame_t *q;

	if (!s_k_n || gAppsUptimeMs - s_k_byte < KISS_QUIET_MS)
		return;
	if (s_k_wait) {
		s_k_wait = s_k_wait > APP_TICK_MS ? (uint16_t)(s_k_wait - APP_TICK_MS) : 0;
		return;
	}
	s_k_rand = s_k_rand * 1103515245u + 12345u;
	if (RADIO_Carrier() || ((s_k_rand >> 16) & 0xFFu) > s_k_p) {
		s_k_wait = (uint16_t)(s_k_slot ? s_k_slot * 10u : APP_TICK_MS);
		return;
	}
	q = &s_k->q[s_k_at];
	s_k_at = (uint8_t)((s_k_at + 1u) % KISS_QN);
	s_k_n--;
	if (q->n < KISS_MIN + 2u || q->n > AX25_MAX_FRAME
	    || fcs(q->f, q->n - 2u) != (uint16_t)(q->f[q->n - 2u] | q->f[q->n - 1u] << 8)) {
		kiss_lost("SPOILED: NOT SENT");
		return;
	}
	if (tx_frame(q->f, q->n, 0)) {
		s_k_sent++;
		s_k_why = 0;
	} else {
		const char *why = RADIO_TxRefusal();
		kiss_lost(why ? why : "TX REFUSED");
	}
	s_redraw = true;
}

/* Every tick on the KISS screen: what the computer sent, and then perhaps a frame on the air */
static void kiss_poll(void)
{
	const SerialFeature_t *c = cable();
	uint8_t b[64];
	uint16_t n;

	if (!c || !s_k)
		return;
	if ((s_k_claim = (uint16_t)(s_k_claim + APP_TICK_MS)) >= KISS_CLAIM_MS) {
		s_k_claim = 0;
		if (c->claim()) {                /* it had been taken (programming): ours again, from a new frame */
			s_k_state = K_HUNT;
			s_k_why = "CABLE WAS TAKEN";
			s_redraw = true;
		}
	}
	for (unsigned k = 0; k < 8u && s_k && (n = c->read(b, sizeof b)) != 0; k++) {
		s_k_byte = gAppsUptimeMs;
		for (unsigned i = 0; i < n && s_k; i++)
			kiss_byte(b[i]);
	}
	if (s_k)
		kiss_send();
}

static void reply_to(const char *call)
{
	if (!same(s_to, call)) {
		put(s_to, call);
		s_m_new = true;
		s_m_acked = 0;
	}
}

static void type_start(void)
{
	put(s_typed, s_mrow ? s_text : s_to);
	TEXT_Start(&s_te, s_typed, s_mrow ? TEXT_N : 9u, s_mrow ? TEXT_FREE : TEXT_CALL);
	s_view = V_TYPE;
}

static void type_key(KEY_Code_t k)
{
	TextResult_t r = TEXT_Key(&s_te, k, gAppsUptimeMs);

	if (r == TEXT_EDITING)
		return;
	s_view = V_MSG;
	if (r == TEXT_CANCEL || same(s_typed, s_mrow ? s_text : s_to))
		return;
	put(s_mrow ? s_text : s_to, s_typed);
	s_m_new = true;
	s_m_acked = 0;
	if (s_mrow < 2u)
		s_mrow++;                        /* TO, TEXT, SEND: MENU goes on */
}

static void read_message(uint8_t i)
{
	s_read = i;
	s_in[i].read = true;
	s_view = V_READ;
}

/* a message or an answer to us */
static void message(const AprsHeard_t *h)
{
	char seq[3] = { (char)('0' + s_m_seq / 10u), (char)('0' + s_m_seq % 10u), 0 };
	unsigned i;

	if (h->kind[0] != 'M') {             /* ACK, REJ: of the one just sent, by the station it went to */
		if (s_m_acked && same(h->from, s_to) && same(h->seq, seq)) {
			s_m_acked = h->kind[0] == 'A' ? 2u : 3u;
			say(h->kind[0] == 'A' ? "MESSAGE RECEIVED" : "MESSAGE REFUSED");
			RADIO_Beep(1500, 60);
		}
		return;
	}
	if (h->seq[0]) {                     /* each copy is acknowledged: our last one may have been lost */
		put(s_ack_to, h->from);
		put(s_ack_seq, h->seq);
		s_ack_ms = ACK_MS;
	}
	for (i = 0; i < s_in_n; i++)
		if (same(s_in[i].from, h->from) && same(s_in[i].seq, h->seq) && same(s_in[i].text, h->text))
			return;                      /* heard already (a digipeater's copy, or sent again) */
	if (s_in_n < INBOX_N)
		s_in_n++;
	for (i = s_in_n - 1u; i; i--)
		s_in[i] = s_in[i - 1u];
	put(s_in[0].from, h->from);
	put(s_in[0].text, h->text);
	put(s_in[0].seq, h->seq);
	s_in[0].t = gAppsUptimeMs;
	s_in[0].read = false;
	if (s_view == V_READ)
		s_read++;                        /* the one on the screen moved down */
	if (s_read >= INBOX_N)
		read_message(0);
	if (s_mrow > 2u && s_mrow < 2u + s_in_n)
		s_mrow++;
	if (s_vmode) {                       /* the main screen: who, and the envelope; read when the app is opened */
		char b[22];
		put(put(b, "MSG FROM "), h->from);
		APP_ModeSay(b, COLOR_WARN);
		APP_Notify();
	} else {
		if (s_view == V_LIST || s_view == V_DETAIL)
			read_message(0);             /* shown at once, unless something is being written or set */
		say("MESSAGE FOR YOU");
	}
	RADIO_Beep(1500, 120);
}

/* As a mode: a station heard (not again within DUP_MS) on the main screen: "W1AW-9 12.3MI NE", or what it is */
static void pop(const Heard_t *e)
{
	static const char DIR[] = "N\0\0NE\0E\0\0SE\0S\0\0SW\0W\0\0NW";   /* 3 bytes each: no table of pointers */
	char b[24], *o = put(b, e->h.from);

	*o++ = ' ';
	*o = 0;
	if (e->h.has_pos && have_pos()) {
		uint16_t brg;
		o = dist_text(o, APRS_Distance(s_c.lat, s_c.lon, e->h.lat, e->h.lon, miles(), &brg));
		o = put(o, miles() ? "MI " : "KM ");
		put(o, &DIR[(unsigned)((brg + 22u) / 45u) % 8u * 3u]);
	} else
		put(o, e->h.kind);
	APP_ModeSay(b, COLOR_INFO);
}

/* ------------------------------------------------------------------ receiving */
static void heard(const uint8_t *frame, unsigned len)
{
	static char text[200];
	char me[10];
	AprsHeard_t h;

	if (s_k)
		kiss_to_pc(frame, len);
	if (!AX25_ToText(frame, len, text, sizeof text))
		return;
	MON_Event("aprs", text);
	APRS_CallText(me, &s_c);
	if (!APRS_Describe(text, me, &h))
		return;
	if (!s_k && (for_me(&h) || h.kind[0] == 'R' || (h.kind[0] == 'A' && h.kind[1] == 'C')))
		message(&h);                     /* in KISS the computer has them */
	for (unsigned i = 0; i < s_n; i++) {  /* heard before: to the top */
		Heard_t e = s_heard[i];
		bool same = true;
		for (unsigned k = 0; same && (e.h.from[k] || h.from[k]); k++)
			same = e.h.from[k] == h.from[k];
		if (!same)
			continue;
		if (gAppsUptimeMs - e.t < DUP_MS && e.count < 255u)
			e.count++;
		else
			e.count = 1;
		e.h = h;
		e.t = gAppsUptimeMs;
		for (unsigned j = i; j; j--)
			s_heard[j] = s_heard[j - 1];
		s_heard[0] = e;
		if (s_vmode && e.count == 1u && !for_me(&h))
			pop(&e);
		s_redraw = true;
		return;
	}
	for (unsigned j = (s_n < HEARD_N ? s_n : HEARD_N - 1u); j; j--)
		s_heard[j] = s_heard[j - 1];
	s_heard[0].h = h;
	s_heard[0].t = gAppsUptimeMs;
	s_heard[0].count = 1;
	if (s_n < HEARD_N)
		s_n++;
	if (s_view == V_LIST)
		s_sel = 0;
	if (!for_me(&h)) {
		RADIO_Beep(1000, 60);
		if (s_vmode)
			pop(&s_heard[0]);
	}
	s_redraw = true;
}

/* The acknowledgement and the timed beacon, both only when nobody else is on the channel. beacon: it may go now (the app:
 * only on the list, not while something is typed) */
static void timers(bool beacon)
{
	uint32_t dt = gAppsUptimeMs - s_last;

	s_last = gAppsUptimeMs;
	if (s_ack_ms) {
		if (s_ack_ms > dt)
			s_ack_ms = (uint16_t)(s_ack_ms - dt);
		else if (RADIO_Carrier())
			s_ack_ms = 1;                /* again next time */
		else {
			s_ack_ms = 0;
			send_ack();
		}
	}
	if (beacon && s_c.every && s_c.call[0]) {
		if (s_beacon_ms > dt)
			s_beacon_ms -= dt;
		else if (RADIO_Carrier())
			s_beacon_ms = 0;
		else
			send_beacon();
	}
}

/* ------------------------------------------------------------------ as a mode of the main screen */
/* The system enters the app with gAppMode set (the main screen's frequency, already tuned) and leaves it at once; it goes on
 * here in the background. Ended (tick(false)) when another app opens or the side, its mode or frequency changes; the
 * radio's own settings back with RADIO_Apply. This app's RAM stays as it is, so the list is here when the app opens. */
/* A data band: the chip's own sound down (REG_48 bits 3-0, its DAC gain), again after the radio sets it. On the wire,
 * which carries that sound, up as the radio sets it (BK4819_SetVolume: 0xF), so the speaker plays the packets. */
static void vm_regs(void)
{
	uint16_t r = BK4819_ReadRegister(0x48);
	uint16_t want = on_wire() ? (uint16_t)(r | 0xFu) : (uint16_t)(r & ~0xFu);

	if (r != want)
		BK4819_WriteRegister(0x48, want);
}

static void vm_end(void)
{
	if (!s_vmode)
		return;
	FSKRX_Stop();
	RADIO_Apply();
	s_vmode = false;
}

static void vm_tick(bool run)
{
	const uint8_t *f;
	unsigned n;

	if (!run) {
		vm_end();
		return;
	}
	if ((n = FSKRX_Poll(&f)) != 0)
		heard(f, n);
	rx_retry();
	timers(true);
	vm_regs();                           /* one register read a tick */
}

/* the settings, the receiver and the timers: as the app (fresh = the beacon timer from the start) or as a mode */
static void start(bool fresh)
{
	uint8_t p[APRS_PACK_LEN];

	APP_AprsConf(p);
	APRS_Unpack(p, &s_c);
	if (fresh || !s_beacon_ms || s_beacon_ms > every_ms())
		s_beacon_ms = every_ms();        /* as a mode: kept while it stops and starts again */
	s_last = gAppsUptimeMs;
	rx_start(true);
}

static void vm_start(void)
{
	s_vmode = true;                      /* first: what rx_start says goes to the main screen */
	start(false);
	vm_regs();                           /* after: the wire keeps the chip's sound */
}

/* ------------------------------------------------------------------ editing */
/* a choice row's value, and one step of it (by = 0: only read) */
static uint8_t choice(int by)
{
	switch (s_row) {
	case S_SSID:   return s_c.ssid = (uint8_t)((s_c.ssid + 16 + by) & 15);
	case S_ICON:   return s_c.icon = (uint8_t)((s_c.icon + (int)APRS_ICONS + by) % (int)APRS_ICONS);
	case S_BEACON: return s_c.every = (uint8_t)((s_c.every + 4 + by) & 3);
	case S_RX:     return s_rx = (uint8_t)((s_rx + (by != 0)) & 1u);   /* the receiver takes it at the settings' EXIT */
	default:
		if (by)
			(void)tx_toggle();
		return s_tx;
	}
}

static bool typed_row(void) { return s_row == S_FREQ || s_row == S_CALL || s_row == S_LAT || s_row == S_LON; }

static void edit_start(void)
{
	s_view = V_EDIT;
	s_ed_n = 0;
	if (!typed_row())
		s_old = choice(0);
	else if (s_row == S_CALL) {
		for (; s_c.call[s_ed_n] && s_ed_n < 6u; s_ed_n++)
			s_ed[s_ed_n] = s_c.call[s_ed_n];
		s_ed[s_ed_n] = 0;
		TEXT_Start(&s_te, s_ed, 6, TEXT_CALL);   /* keypad letters, F numbers (ui/textentry.h) */
	} else
		s_ed_neg = (s_row == S_LAT ? s_c.lat : s_c.lon) < 0;
}

static void edit_done(void)
{
	if (s_row == S_FREQ) {
		uint32_t f = 0;

		if (s_ed_n) {
			for (unsigned k = 0; k < 6u; k++)
				f = f * 10u + (k < s_ed_n ? (uint32_t)(s_ed[k] - '0') : 0u);
			f *= 100u;                       /* kHz to 10 Hz */
			if (s_ed_n < 3u || f < 13000000u || f > 52000000u) {
				say("130 TO 520 MHZ");
				return;
			}
		}
		s_freq = f;                          /* none typed: the region's again */
	} else if (s_row == S_CALL) {
		char cs[7];
		uint8_t ss;
		s_ed[s_ed_n] = 0;
		if (!s_ed_n)
			s_c.call[0] = 0;
		else if (AX25_ParseCall(s_ed, cs, &ss))
			for (unsigned k = 0; k < 7u; k++)
				s_c.call[k] = cs[k];
		else {
			say("NOT A CALL SIGN");
			TEXT_Start(&s_te, s_ed, 6, TEXT_CALL);   /* go on typing */
			return;
		}
	} else {
		unsigned dd = s_row == S_LAT ? 2u : 3u;
		uint32_t deg = 0, min10 = 0;
		int32_t v;
		if (s_ed_n < dd + 3u) {
			say("TYPE ALL DIGITS");
			return;
		}
		for (unsigned k = 0; k < dd; k++)
			deg = deg * 10u + (uint32_t)(s_ed[k] - '0');
		for (unsigned k = dd; k < dd + 3u; k++)
			min10 = min10 * 10u + (uint32_t)(s_ed[k] - '0');
		if (min10 >= 600u || deg > (s_row == S_LAT ? 89u : 179u)) {
			say("OUT OF RANGE");
			return;
		}
		v = (int32_t)(deg * 6000u + min10 * 10u);
		if (s_ed_neg)
			v = -v;
		if (s_row == S_LAT)
			s_c.lat = v;
		else
			s_c.lon = v;
	}
	s_view = V_SET;
}

static void edit_key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (!typed_row()) {
		if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
			(void)choice(k == KEY_ACT_UP ? 1 : -1);
		else if (k == KEY_ACT_MENU)
			s_view = V_SET;
		else if (k == KEY_ACT_EXIT) {        /* as it was */
			if (s_row == S_SSID)
				s_c.ssid = s_old;
			else if (s_row == S_ICON)
				s_c.icon = s_old;
			else if (s_row == S_BEACON)
				s_c.every = s_old;
			else if (s_row == S_RX)
				s_rx = s_old;
			else
				s_tx = s_old;
			s_view = V_SET;
		}
	} else if (s_row == S_CALL) {
		TextResult_t r = TEXT_Key(&s_te, k, gAppsUptimeMs);
		s_ed_n = s_te.len;
		if (r == TEXT_DONE)
			edit_done();
		else if (r == TEXT_CANCEL)
			s_view = V_SET;
	} else if (k == KEY_ACT_EXIT) {
		s_view = V_SET;
	} else if (k == KEY_ACT_MENU) {
		edit_done();
	} else if (k == KEY_STAR) {
		if (s_row == S_FREQ)
			s_ed_n = 0;
		else
			s_ed_neg = !s_ed_neg;
	} else if (d >= 0) {
		unsigned dd = s_row == S_LAT ? 2u : 3u;
		if (s_ed_n < (s_row == S_FREQ ? 6u : dd + 3u))
			s_ed[s_ed_n++] = (char)('0' + d);
	}
	s_redraw = true;
}

/* ------------------------------------------------------------------ the cable monitor (debug builds) */
#if DEBUGGING
static char *ph(char *o, uint32_t v, unsigned d)
{
	for (unsigned k = d; k; k--) {
		unsigned x = v >> (4u * (k - 1u)) & 15u;
		*o++ = (char)(x < 10u ? '0' + x : 'A' + x - 10u);
	}
	*o = 0;
	return o;
}

static bool mword(const char **s, const char *w)
{
	const char *p = *s;
	while (*w)
		if (*p++ != *w++)
			return false;
	if (*p && *p != ' ')
		return false;
	while (*p == ' ')
		p++;
	*s = p;
	return true;
}

static uint32_t mhex(const char **s)
{
	uint32_t v = 0;
	const char *p = *s;
	for (;; p++) {
		char c = *p;
		if (c >= '0' && c <= '9') v = v << 4 | (uint32_t)(c - '0');
		else if (c >= 'A' && c <= 'F') v = v << 4 | (uint32_t)(c - 'A' + 10);
		else if (c >= 'a' && c <= 'f') v = v << 4 | (uint32_t)(c - 'a' + 10);
		else break;
	}
	while (*p == ' ')
		p++;
	*s = p;
	return v;
}

static bool mon(const char *a)
{
	char b[120], *o;
	const FskRxStat_t *st = FSKRX_Stat();

	if (mword(&a, "stat")) {
		o = put(b, "@syncs ");
		o = APPS_PutInt(o, st->syncs);
		o = put(o, " done ");
		o = APPS_PutInt(o, st->done);
		o = put(o, " words ");
		o = APPS_PutInt(o, st->words);
		o = put(o, " frames ");
		o = APPS_PutInt(o, st->frames);
		o = put(o, " bad ");
		o = APPS_PutInt(o, st->bad);
		o = put(o, " mode ");
		o = APPS_PutInt(o, st->mode);
		o = put(o, " order ");
		o = APPS_PutInt(o, st->order == 0xFF ? -1 : st->order);
		o = put(o, FSKRX_Inverted() ? " sync 0101" : " sync FEFE");
		MON_Line(b);
#ifdef SYS_FEATURE_FSKTX
		if (modem()) {                   /* the modem's last send */
			const FskTxStat_t *t = modem()->stat();
			o = put(b, s_tx ? "@tx modem" : "@tx tone");
			o = put(o, ", modem bytes ");
			o = APPS_PutInt(o, t->bytes);
			o = put(o, " refills ");
			o = APPS_PutInt(o, t->refills);
			o = put(o, " ms ");
			o = APPS_PutInt(o, t->ms);
			o = put(o, " order ");
			o = APPS_PutInt(o, t->order);
			o = put(o, " result ");
			o = APPS_PutInt(o, t->result);
			MON_Line(b);
		}
#endif
		o = put(b, "@regs");
		{
			static const uint8_t R[] = { 0x02, 0x0C, 0x3F, 0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x70, 0x72 };
			for (unsigned i = 0; i < sizeof R; i++) {
				*o++ = ' ';
				o = ph(o, R[i], 2);
				*o++ = '=';
				o = ph(o, BK4819_ReadRegister(R[i]), 4);
			}
		}
		MON_Line(b);
		return true;
	}
	if (mword(&a, "raw")) {
		uint16_t w[FSKRX_RAW];           /* not static: the debug build's module RAM is full */
		unsigned n = FSKRX_Raw(w);
		for (unsigned i = 0; i < n; ) {
			o = put(b, "@");
			for (unsigned k = 0; k < 16u && i < n; k++, i++) {
				o = ph(o, w[i], 4);
				*o++ = ' ';
			}
			*o = 0;
			MON_Line(b);
		}
		return true;
	}
	if (mword(&a, "tx")) {                /* tx 0 = TONE, tx 1 = MODEM */
		if ((mhex(&a) & 1u) != s_tx)
			(void)tx_toggle();
		MON_Line(s_tx ? "@tx modem" : "@tx tone");
		s_redraw = true;
		return true;
	}
	if (mword(&a, "sync")) {             /* sync HHHH LLLL, or sync 0 0 = the flags, taking turns */
		uint16_t hi = (uint16_t)mhex(&a);
		FSKRX_SetSync(hi, (uint16_t)mhex(&a));
		return true;
	}
	if (mword(&a, "restart")) {
		rx_start(true);
		return true;
	}
	if (mword(&a, "rx")) {                /* rx 0 = CHIP, rx 1 = WIRE (RECEIVE, kept when the app closes); says what runs */
		s_rx = (uint8_t)(mhex(&a) & 1u);
		rx_start(true);
		MON_Line(on_wire() ? "@rx wire" : "@rx chip");
		s_redraw = true;
		return true;
	}
	if (mword(&a, "beacon")) {
		send_beacon();
		MON_Line(s_say);
		return true;
	}
	if (mword(&a, "conf")) {
		o = put(b, "@call ");
		o = APRS_CallText(o, &s_c);
		o = put(o, " lat ");
		o = APRS_LatText(o, s_c.lat);
		o = put(o, " lon ");
		o = APRS_LonText(o, s_c.lon);
		o = put(o, " icon ");
		o = put(o, APRS_IconName(s_c.icon));
		o = put(o, " every ");
		APPS_PutInt(o, s_c.every * 10);
		MON_Line(b);
		return true;
	}
	if (mword(&a, "heard")) {            /* heard <tnc2 text>: as if received (tests the list without a signal) */
		uint8_t f[AX25_MAX_FRAME];
		char src[10], dst[8], *p = src;
		const char *t = a, *info;
		unsigned n;
		while (*t && *t != '>' && p < src + 9)
			*p++ = *t++;
		*p = 0;
		if (*t++ != '>')
			return false;
		for (p = dst; *t && *t != ':' && *t != ',' && p < dst + 7; )
			*p++ = *t++;
		*p = 0;
		for (info = t; *info && *info != ':'; info++)
			;
		if (!*info)
			return false;
		info++;
		{
			unsigned il = 0;
			while (info[il])
				il++;
			n = AX25_BuildUi(f, sizeof f, dst, src, "", (const uint8_t *)info, il);
		}
		if (!n)
			return false;
		heard(f, n - 2u);
		return true;
	}
	MON_Line("@app: stat raw tx N rx N sync HHHH LLLL restart beacon conf heard TNC2");
	return mword(&a, "help");
}
#endif

/* ------------------------------------------------------------------ the app */
static void enter(void)
{
	load_kept();                         /* here: a background tick reads nothing from the app's flash */
	if (gAppMode) {                      /* as the main screen's mode */
		vm_start();
		return;
	}
	s_vfo_was = gVfo;
	APP_HoldSaves(true);
	gVfo.freq = aprs_freq();
	gVfo.tx_freq = 0;
	gVfo.rx_only = false;
	gVfo.rx_tone = gVfo.tx_tone = 0;
	gVfo.narrow = false;
	gVfo.mod = MOD_FM;
	gVfo.ptt_id = 0;
	RADIO_Apply();
	start(true);
#if DEBUGGING
	gMonApp = mon;
#endif
	s_view = V_LIST;
	s_sel = 0;
	s_say_ms = 0;
	s_redraw = true;
	s_drawn = 0xFF;
}

static void leave(void)
{
	uint8_t p[APRS_PACK_LEN];

	kiss_end(0);
	if (s_vmode) {
		if (!APP_Background(vm_tick))
			vm_end();
		return;
	}
	FSKRX_Stop();
#if DEBUGGING
	gMonApp = 0;
#endif
	gVfo = s_vfo_was;
	RADIO_Apply();
	APP_HoldSaves(false);
	APRS_Pack(&s_c, p);
	APP_SetAprsConf(p);
	if ((s_freq != s_kept.freq || s_rx != s_kept.rx) && store()) {
		Kept_t k = { s_freq, s_rx };

		if (store()->save(KEEP_KEY, &k, sizeof k) == sizeof k)
			s_kept = k;
	}
}

static AppsResult_t key(KEY_Code_t k)
{
	if (s_view == V_KISS) {
		if (k == KEY_ACT_EXIT)
			kiss_end(0);
		else if (k == KEY_0 && tx_toggle())
			say(s_tx ? "SEND BY MODEM (TEST)" : "SEND BY TONE");
		s_redraw = true;
		return APPS_STAY;
	}
	if (s_view == V_EDIT) {
		edit_key(k);
		return APPS_STAY;
	}
	if (s_view == V_TYPE) {
		type_key(k);
		s_redraw = true;
		return APPS_STAY;
	}
	if (s_view == V_READ) {
		if (k == KEY_ACT_EXIT)
			s_view = V_MSG;
		else if (k == KEY_ACT_MENU) {
			reply_to(s_in[s_read].from);
			s_mrow = 1;
			type_start();
		} else if (k == KEY_ACT_UP && s_read)
			read_message((uint8_t)(s_read - 1u));
		else if (k == KEY_ACT_DOWN && s_read + 1u < s_in_n)
			read_message((uint8_t)(s_read + 1u));
		s_redraw = true;
		return APPS_STAY;
	}
	if (s_view == V_MSG) {
		unsigned rows = 3u + s_in_n;
		if (k == KEY_ACT_EXIT)
			s_view = V_LIST;
		else if (k == KEY_ACT_UP)
			s_mrow = (uint8_t)((s_mrow + rows - 1u) % rows);
		else if (k == KEY_ACT_DOWN)
			s_mrow = (uint8_t)((s_mrow + 1u) % rows);
		else if (k == KEY_ACT_MENU) {
			if (s_mrow < 2u)
				type_start();
			else if (s_mrow == 2u)
				send_message();
			else
				read_message((uint8_t)(s_mrow - 3u));
		}
		s_redraw = true;
		return APPS_STAY;
	}
	if (s_view == V_SET) {
		if (k == KEY_ACT_EXIT) {
			uint8_t p[APRS_PACK_LEN];
			APRS_Pack(&s_c, p);
			APRS_Unpack(p, &s_c);             /* as it will be kept (1/10 minute) */
			s_beacon_ms = every_ms();
			s_view = V_LIST;
			if (gVfo.freq != aprs_freq()) {
				gVfo.freq = aprs_freq();
				RADIO_Apply();
				rx_start(true);
			} else if (s_rx != on_wire())    /* RECEIVE changed (or WIRE again, if the chip's modem ran for it) */
				rx_start(true);
		} else if (k == KEY_ACT_UP)
			s_row = (uint8_t)((s_row + S_N - 1u) % S_N);
		else if (k == KEY_ACT_DOWN)
			s_row = (uint8_t)((s_row + 1u) % S_N);
		else if (k == KEY_ACT_MENU)
			edit_start();
		s_redraw = true;
		return APPS_STAY;
	}
	if (s_view == V_DETAIL) {
		if (k == KEY_ACT_EXIT || k == KEY_ACT_MENU)
			s_view = V_LIST;
		else if (k == KEY_2) {               /* a message to this station */
			reply_to(s_heard[s_sel].h.from);
			s_mrow = 1;
			s_view = V_MSG;
		}
		else if (k == KEY_ACT_UP && s_sel)
			s_sel--;
		else if (k == KEY_ACT_DOWN && s_sel + 1u < s_n)
			s_sel++;
		s_redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (k == KEY_ACT_UP && s_sel)
		s_sel--;
	else if (k == KEY_ACT_DOWN && s_sel + 1u < s_n)
		s_sel++;
	else if (k == KEY_ACT_MENU && s_n)
		s_view = V_DETAIL;
	else if (k == KEY_STAR) {
		s_view = V_SET;
		s_row = 0;
	} else if (k == KEY_2) {
		s_view = V_MSG;
		s_mrow = unread() ? 3u : s_to[0] ? 1u : 0u;
	} else if (k == KEY_1)
		send_beacon();
	else if (k == KEY_3)
		kiss_start();
	else if (k == KEY_0 && tx_toggle())
		say(s_tx ? "SEND BY MODEM (TEST)" : "SEND BY TONE");
	s_redraw = true;
	return APPS_STAY;
}

static AppsResult_t tick(bool full)
{
	const uint8_t *f;
	unsigned n = FSKRX_Poll(&f);

	if (n)
		heard(f, n);
	rx_retry();
	if (s_view == V_KISS)
		kiss_poll();
#if DEBUGGING
	{
		static uint16_t syn;
		if (FSKRX_Stat()->syncs != syn) {
			char b[12];
			syn = FSKRX_Stat()->syncs;
			APPS_PutInt(b, syn);
			MON_Event("fsk sync", b);
		}
	}
#endif
	if (s_say_ms && (s_say_ms = s_say_ms > APP_TICK_MS ? (uint16_t)(s_say_ms - APP_TICK_MS) : 0) == 0)
		s_redraw = true;
	if ((s_stat_ms = (uint16_t)(s_stat_ms + APP_TICK_MS)) >= 1000u) {   /* counts and ages */
		s_stat_ms = 0;
		if (s_view == V_LIST)
			s_redraw = true;
	}
	timers(s_view == V_LIST);
	if (full || s_redraw || s_drawn != s_view) {
		draw(full || (s_drawn != s_view && s_view <= V_DETAIL) || (s_drawn >= V_SET) != (s_view >= V_SET) || (s_drawn >= V_MSG) != (s_view >= V_MSG));   /* the title */
		s_drawn = s_view;
		s_redraw = false;
	}
	return APPS_STAY;
}

USER_APP_FULL("APRS", enter, key, tick, leave, false, false,
	"UP/DN  PICK\nMENU  DETAILS\n1  SEND BEACON\n2  MESSAGES\n3  KISS TNC (CABLE)\n*  SETTINGS\n0  TONE OR MODEM\nEXIT  LEAVE\nIN SETTINGS:\nMENU  PICK OR KEEP\nUP/DN  CHANGE\n*  N/S OR E/W", 0);
