/*
 * POCO F7 (onyx, SM8735): charging (included by sm8850_dsp.c).
 *
 * The charger is the audio DSP's: its firmware finds out what is plugged in, speaks USB Power Delivery with it and drives
 * the charging chip, with that chip's own protections. The operating system tells it the limits -- input current, charge
 * current, the voltage to stop at -- by the battery's temperature and the kind of charger; without being told it keeps to
 * its own small ones. The messages go over the channel PMIC_RTR_ADSP_APPS (battmgr's, sm8850_dsp.c), in Xiaomi's layout:
 * header, property, sequence number, 256 bytes; answered with a result before the sequence number. Layout, property
 * numbers and the order of things: Xiaomi's published kernel for this phone (drivers/power/supply/mca). Limits: the tree's
 * tables (mca_buckchg_jeita*, mca_strategy_buckchg). Which of the tables is this battery's is not known here: the lowest
 * of them is taken everywhere, and charging stops at 46 degrees (Xiaomi: 55) and below 0 (Xiaomi: -10).
 *
 * What is NOT done: the charge pump (SC8581, 90 W). It puts the charger's current into the battery past the charging chip
 * and its protections; the system has to steer the charger's voltage several times a second and watch both chips' alarms.
 *
 * boot-arg charge=N: 0 nothing is sent, 1 limits at 5 V, 2 (the default) also 9 V from a Power Delivery charger that
 * offers it. Lines: "onyx-charge: ...".
 */
extern bool hakios_onyx_gauge(int *mv, int *ma, int *hundredths, int *percent);      /* vbat.c: false without a fresh, whole reading */

#define MCA_READ                1u
#define MCA_WRITE               2u
#define MCA_CHARGER_STATE       0x2001u         /* 1 trickle, 2 precharge, 3 constant current, 4 constant voltage, 5 done, 7 off */
#define MCA_CHARGE_ENABLE       0x2003u         /* (a byte) */
#define MCA_CHARGE_MA           0x2005u
#define MCA_DONE_MA             0x2006u
#define MCA_FULL_MV             0x2007u
#define MCA_INPUT_MA            0x2008u
#define MCA_INPUT_SUSPEND       0x2019u         /* (a byte) */
#define MCA_BUS_UV              0x20002u
#define MCA_BUS_UA              0x20004u
#define MCA_USB_TYPE            0x2000cu
#define MCA_PD_OFFERS           0x21011u        /* 7 times: lowest mV, highest mV, highest mA */
#define MCA_PD_FIXED_MV         0x21018u

#define CHARGE_PD_FIRST         10
#define CHARGE_PD_LAST          12
#define CHARGE_FULL_MV          4440            /* the lowest of the tree's tables at 35..48 degrees; used below that too */
#define CHARGE_FULL_COLD_MV     4100            /* ... at 0..5 */
#define CHARGE_STOP_MV          4480            /* over this on the gauge: something is wrong */
#define CHARGE_DONE_MA          600
#define CHARGE_MOST_MA          3000            /* chg_pd */

static struct {
	volatile uint32_t answers;
	uint32_t opcode, property, sequence, result;
	uint32_t words[21];
	uint32_t asked;
	volatile uint32_t notices;
} mca;

static struct {
	volatile int type, bus_uv, input_ma, state;
	volatile bool known;
	bool runs;
} charger;

/* what iOS is told of the charger (vbat.c); false while the DSP has not said */
bool hakios_onyx_charger(int *type, int *bus_uv, int *input_ma, int *state);
bool
hakios_onyx_charger(int *type, int *bus_uv, int *input_ma, int *state)
{
	*type = charger.type;
	*bus_uv = charger.bus_uv;
	*input_ma = charger.input_ma;
	*state = charger.state;
	return charger.known;
}

/* from battmgr_input(): true if the message is one of these */
static bool
mca_input(const uint8_t *data, uint32_t length)
{
	uint32_t header[6];

	if (!dsp_is_sm8735() || length < sizeof(header)) {
		return false;
	}
	memcpy(header, data, sizeof(header));
	if (header[0] != BATTMGR_OWNER) {
		return false;
	}
	if (header[1] == BATTMGR_NOTICE) {
		mca.notices++;                          /* (something was plugged in, pulled out or recognised: looked at at once) */
		return true;
	}
	if (header[1] != BATTMGR_REQUEST || (header[2] != MCA_READ && header[2] != MCA_WRITE)) {
		return false;
	}
	mca.opcode = header[2];
	mca.property = header[3];
	mca.result = header[4];
	mca.sequence = header[5];
	bzero(mca.words, sizeof(mca.words));
	memcpy(mca.words, data + sizeof(header), MIN(length - (uint32_t)sizeof(header), (uint32_t)sizeof(mca.words)));
	os_atomic_inc(&mca.answers, release);
	return true;
}

/* one message and its answer (half a second at most); one thread only (charge_thread). 0: done, else what the DSP said or ~0 */
static uint32_t
mca_call(uint32_t opcode, uint32_t property, const void *data, uint32_t length)
{
	static struct {
		uint32_t owner, type, opcode, property, sequence;
		uint8_t data[256];
	} q;
	uint32_t before = os_atomic_load(&mca.answers, acquire);

	bzero(&q, sizeof(q));
	q.owner = BATTMGR_OWNER;
	q.type = BATTMGR_REQUEST;
	q.opcode = opcode;
	q.property = property;
	q.sequence = ++mca.asked;
	if (data != NULL) {
		memcpy(q.data, data, MIN(length, (uint32_t)sizeof(q.data)));
	}
	if (glink_send(&glink.channel[CHANNEL_PMIC], &q, sizeof(q)) != 0) {
		return ~0u;
	}
	for (unsigned ms = 0; ms < 500; ms += 2) {
		uint32_t now = os_atomic_load(&mca.answers, acquire);

		if (now != before) {
			before = now;
			if (mca.sequence == q.sequence && mca.property == property && mca.opcode == opcode) {
				return mca.result;
			}
		}
		sleep_ms(2);
	}
	return ~0u;
}

static bool
mca_get(uint32_t property, int *value)
{
	if (mca_call(MCA_READ, property, NULL, 0) != 0) {
		return false;
	}
	*value = (int)mca.words[0];
	return true;
}

static unsigned charge_refused;                 /* settings the DSP did not take */
static uint32_t charge_refused_last[2];         /* ... the last one: property, result */

static bool
mca_set(uint32_t property, uint32_t value, uint32_t length)
{
	uint32_t result = mca_call(MCA_WRITE, property, &value, length);

	if (result != 0) {
		charge_refused++;
		charge_refused_last[0] = property;
		charge_refused_last[1] = result;
	}
	return result == 0;
}

struct charge_limits {
	bool on;
	int input_ma, charge_ma, full_mv;
};

/* by the kind of charger at 5 V, as the tree has them (in_*, chg_*); a computer's port 900 mA: USB 3's, not the tree's 500,
 * on which this system runs the battery down */
static void
charge_by_type(int type, struct charge_limits *l)
{
	switch (type) {
	case 1: case 2:                                 /* a computer's port, one that charges */
		l->input_ma = 900; l->charge_ma = 900; break;
	case 3: case 5: case 6: case 7: case 8: case 9: /* a charger; a quick one, at 5 V; Type-C current */
		l->input_ma = 1500; l->charge_ma = 2000; break;
	case 4: case 15:
		l->input_ma = 1000; l->charge_ma = 1000; break;
	case 10: case 11: case 12:                      /* Power Delivery */
		l->input_ma = 1600; l->charge_ma = CHARGE_MOST_MA; break;
	default:
		l->input_ma = 500; l->charge_ma = 500; break;
	}
}

/* by the battery's temperature; `was' is what it was the last time: 2 degrees of play on the way back to more */
static int
charge_by_temperature(int hundredths, int was, struct charge_limits *l)
{
	static const struct { int below, most_ma, full_mv; } bands[] = {
		{ 0, 0, CHARGE_FULL_COLD_MV }, { 500, 600, CHARGE_FULL_COLD_MV }, { 1000, 900, CHARGE_FULL_MV },
		{ 4300, CHARGE_MOST_MA, CHARGE_FULL_MV }, { 4600, 1500, CHARGE_FULL_MV }, { 0x7fffffff, 0, CHARGE_FULL_COLD_MV },
	};
	const int best = 3;
	int band = 0;

	while (hundredths >= bands[band].below) {
		band++;
	}
	if (was > best && band < was && hundredths >= bands[was - 1].below - 200) {
		band = was;
	} else if (was >= 0 && was < best && band > was && hundredths < bands[was].below + 200) {
		band = was;
	}
	l->charge_ma = MIN(l->charge_ma, bands[band].most_ma);
	l->full_mv = bands[band].full_mv;
	l->on = bands[band].most_ma != 0;
	return band;
}

static bool
charge_tell(const struct charge_limits *l, bool voltage_changed)
{
	bool good = true;

	if (!l->on) {
		good = mca_set(MCA_CHARGE_ENABLE, 0, 1);
		return mca_set(MCA_INPUT_MA, (uint32_t)l->input_ma, 4) && good;     /* (the phone still runs from the cable) */
	}
	if (voltage_changed) {
		good &= mca_set(MCA_CHARGE_ENABLE, 0, 1);       /* (Xiaomi's way: the chip takes up a new voltage from rest) */
	}
	good &= mca_set(MCA_FULL_MV, (uint32_t)l->full_mv, 4);
	good &= mca_set(MCA_DONE_MA, CHARGE_DONE_MA, 4);
	if (!good) {
		return false;                                   /* (no charging on without the voltage it is to stop at) */
	}
	good &= mca_set(MCA_CHARGE_MA, (uint32_t)l->charge_ma, 4);
	good &= mca_set(MCA_INPUT_MA, (uint32_t)l->input_ma, 4);
	good &= mca_set(MCA_INPUT_SUSPEND, 0, 1);
	return good && mca_set(MCA_CHARGE_ENABLE, 1, 1);
}

/* the charger's voltage changed, its current kept small meanwhile: true once the bus is there */
static bool
charge_volts(int mv)
{
	int bus = 0;

	if (!mca_set(MCA_INPUT_MA, 500, 4) || !mca_set(MCA_PD_FIXED_MV, (uint32_t)mv, 4)) {
		return false;
	}
	for (unsigned i = 0; i < 30; i++) {
		sleep_ms(100);
		if (mca_get(MCA_BUS_UV, &bus) && (mv == 9000 ? bus > 7600000 && bus < 10000000 : bus > 4000000 && bus < 6000000)) {
			return true;
		}
	}
	return false;
}

/* what a Power Delivery charger gives at `mv', in mA; 0: it does not offer that */
static int
charge_offer(int mv)
{
	int ma = 0;

	if (mca_call(MCA_READ, MCA_PD_OFFERS, NULL, 0) != 0) {
		return 0;
	}
	for (unsigned i = 0; i < 7; i++) {
		const uint32_t *o = &mca.words[3 * i];

		if (o[0] == (uint32_t)mv && o[1] == (uint32_t)mv && o[2] >= 500 && o[2] <= 6500) {
			ma = MAX(ma, (int)o[2]);
		}
	}
	return ma;
}

static void
charge_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct charge_limits was = { 0 };
	uint32_t mode = 2, seen = 0;
	int band = -1, plugged = 0, unanswered = 0, good_rounds = 0, last_type = -1, offer_5 = 0, offer_9 = 0;
	bool told = false, nine = false, nine_failed = false, trouble = false;
	const char *why = "";

	PE_parse_boot_argn("charge", &mode, sizeof(mode));
	for (unsigned ms = 0; ms < 60000 && mode != 0 && !glink.channel[CHANNEL_PMIC].open; ms += 50) {
		sleep_ms(50);
	}
	if (mode == 0 || !glink.channel[CHANNEL_PMIC].open) {
		tell("onyx-charge: %s\n", mode == 0 ? "charge=0: nothing is told to the charger" :
		    "THE DSP HAS NOT OPENED THE CHARGER'S CHANNEL: the firmware's own limits stay");
		charger.runs = false;
		thread_terminate(current_thread());
	}
	for (unsigned round = 0; glink.up && !glink.broken && glink.channel[CHANNEL_PMIC].open; round++) {
		struct charge_limits l = { 0 };
		int type = 0, bus = 0, state = 0, bus_ua = 0, mv = 0, ma = 0, hundredths = 0, percent = 0, new_band;
		bool answered, gauge, changed = false;

		seen = mca.notices;
		answered = mca_get(MCA_BUS_UV, &bus) && mca_get(MCA_USB_TYPE, &type) && mca_get(MCA_CHARGER_STATE, &state);
		(void)mca_get(MCA_BUS_UA, &bus_ua);
		if (!answered) {
			if (unanswered++ < 2 || unanswered % 60 == 0) {
				tell("onyx-charge: the DSP does not answer for the charger (%d times; the last result %#x)\n", unanswered, mca.result);
			}
			charger.known = false;
			sleep_ms(5000);
			continue;
		}
		unanswered = 0;
		gauge = hakios_onyx_gauge(&mv, &ma, &hundredths, &percent);
		charger.type = type;
		charger.bus_uv = bus;
		charger.state = state;
		charger.known = true;
		if (bus < 4000000) {
			/* nothing plugged in: nothing to say, and all that was found out about the last charger is forgotten */
			if (plugged != 0 || round == 0) {
				tell("onyx-charge: nothing is plugged in (bus %d mV, state %d)\n", bus / 1000, state);
			}
			plugged = good_rounds = offer_5 = offer_9 = 0;
			told = nine = nine_failed = trouble = false;
			band = last_type = -1;
			charger.input_ma = 0;
			why = "";
		} else {
			plugged++;
			if (type != last_type) {
				last_type = type;
				good_rounds = offer_5 = offer_9 = 0;
				nine = nine_failed = false;
			}
			if (type == 0 && plugged < 4) {
				sleep_ms(1000);                 /* (it is being recognised) */
				continue;
			}
			if (type >= CHARGE_PD_FIRST && type <= CHARGE_PD_LAST && (offer_5 == 0 || (offer_9 == 0 && plugged < 12))) {
				offer_5 = charge_offer(5000);
				offer_9 = charge_offer(9000);
			}
			charge_by_type(type, &l);
			if (type >= CHARGE_PD_FIRST && type <= CHARGE_PD_LAST) {
				l.input_ma = MIN(l.input_ma, nine ? offer_9 : offer_5 != 0 ? offer_5 : 500);
			}
			if (gauge) {
				new_band = charge_by_temperature(hundredths, band, &l);
				band = new_band;
				if (!trouble && (mv > CHARGE_STOP_MV || ma > 4500 || bus > 10500000)) {
					trouble = true;         /* (until it is unplugged) */
					tell("onyx-charge: STOPPED until it is unplugged: battery %d mV, %d mA, bus %d mV\n", mv, ma, bus / 1000);
				}
				if (trouble) {
					l.on = false;
				}
				why = trouble ? "stopped: a reading out of bounds" : l.on ? "" : hundredths < 1000 ? "too cold" : "too hot";
			} else {
				l.on = false;
				l.full_mv = CHARGE_FULL_COLD_MV;
				why = "no reading of the battery";
			}
			/* 9 V no longer there, or no longer wanted: back to 5 V */
			if (nine && (bus < 7600000 || !l.on || percent >= 95)) {
				nine_failed = bus < 7600000 || nine_failed;
				(void)charge_volts(5000);
				nine = false;
				told = false;
				l.input_ma = MIN(1600, offer_5 != 0 ? offer_5 : 500);
				tell("onyx-charge: back to 5 V (bus was %d mV, %d %%)\n", bus / 1000, percent);
			}
			changed = !told || l.on != was.on || l.input_ma != was.input_ma || l.charge_ma != was.charge_ma ||
			    l.full_mv != was.full_mv;
			if (changed || round % 3 == 0) {
				bool good = charge_tell(&l, !told || l.full_mv != was.full_mv);

				good_rounds = good ? good_rounds + 1 : 0;
				told = good;
				was = l;
				charger.input_ma = l.on ? l.input_ma : 0;
			}
			/* after some seconds that went well at 5 V: 9 V, if the charger offers it */
			if (mode >= 2 && !nine && !nine_failed && l.on && told && good_rounds >= 2 && plugged >= 3 && offer_9 >= 1000 &&
			    type >= CHARGE_PD_FIRST && type <= CHARGE_PD_LAST && percent < 90 && l.charge_ma == CHARGE_MOST_MA) {
				nine = charge_volts(9000);
				nine_failed = !nine;
				if (!nine) {
					(void)charge_volts(5000);
				}
				told = false;                   /* (the input current was taken down for it: said again at once) */
				tell("onyx-charge: 9 V asked for: %s\n", nine ? "IT IS THERE" : "REFUSED, staying at 5 V");
				continue;
			}
		}
		if (changed || round < 2 || round % 12 == 0) {
			tell("onyx-charge: charger type %d, bus %d mV %d mA, state %d; it offers %d mA at 5 V, %d at 9 V; %u settings refused "
			    "(last %#x: %#x)\n", type, bus / 1000, bus_ua / 1000, state, offer_5, offer_9, charge_refused,
			    charge_refused_last[0], charge_refused_last[1]);
			tell("onyx-charge: ... told %s, %d mA in, %d mA to %d mV; battery %d %%, %d mV, %d mA, %d.%d C%s%s\n",
			    plugged == 0 ? "nothing" : l.on ? "ON" : "OFF", l.input_ma, l.charge_ma, l.full_mv, percent, mv, ma,
			    hundredths / 100, (hundredths < 0 ? -hundredths : hundredths) % 100 / 10, why[0] ? ": " : "", why);
		}
		/* (five seconds, less when the DSP has something to say; never less than one) */
		sleep_ms(1000);
		for (unsigned ms = 1000; ms < 5000 && mca.notices == seen; ms += 100) {
			sleep_ms(100);
		}
	}
	charger.known = false;
	charger.runs = false;
	tell("onyx-charge: the DSP's link is down: the charger keeps what it was told\n");
	thread_terminate(current_thread());
}

static void
charge_start(void)
{
	thread_t thread;

	if (!dsp_is_sm8735() || charger.runs) {
		return;
	}
	charger.runs = true;
	if (kernel_thread_start(charge_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		charger.runs = false;
	}
}
