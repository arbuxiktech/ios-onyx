/*
 * CMPedometer and CMMotionActivityManager (2026-12-23), part of motion.m. Apple's come from the motion processor by way of
 * locationd, which this phone has not got. The steps are the sensor hub's own (hw.sensors.steps, .step_slots: the kernel's
 * ssc_sm8850.h). A hub that has told none: counted here from the accelerometer, only while the app looks.
 *   distance: the steps times 0.7 m (an estimate: nobody's height is known here); floors: no barometer is asked, none
 *   activity: running / walking by the steps of the last seconds, stationary by a still accelerometer, else unknown
 */
#define STEP_SLOTS 288
#define STEP_SLOT_S 300.0
#define STEP_M 0.7

static struct {         /* our own count (with `lock' held) */
	double g, last_peak, still_since, last_t;
	unsigned run, steps;
	bool high;
	double at[64];  /* when each of the last ones was */
} own;

/* a sample's strength A (g) at T: a step is a peak over 1.12 g, 0.25 to 1.5 s after the last; four in a row begin the count */
static void own_step(double a, double t)
{
	if (own.last_t == 0 || t - own.last_t > 1) { own.g = 1; own.run = 0; own.high = false; own.still_since = t; own.last_peak = 0; }
	double dt = own.last_t == 0 ? 0 : fmin(t - own.last_t, 0.1);
	own.last_t = t;
	own.g += (a - own.g) * dt / (0.05 + dt);
	if (fabs(a - 1) > 0.06) own.still_since = t;
	if (!own.high && own.g > 1.12) {
		double since = t - own.last_peak;
		own.high = true;
		if (since < 0.25) return;
		own.run = since <= 1.5 ? own.run + 1 : 1;
		own.last_peak = t;
		unsigned add = own.run == 4 ? 4 : own.run > 4 ? 1 : 0;
		while (add--) own.at[own.steps++ % 64] = t;
	} else if (own.high && own.g < 1.04) own.high = false;
}

static int hub_steps(void)
{
	int n = -1;
	size_t len = sizeof(n);
	return sysctlbyname("hw.sensors.steps", &n, &len, NULL, 0) == 0 ? n : -1;
}

/* the steps from S1 to S2 seconds ago (S1 the longer ago), by the hub's five minutes */
static int slot_steps(double s1, double s2)
{
	uint16_t slot[STEP_SLOTS];
	size_t len = sizeof(slot);
	if (s1 <= 0 || sysctlbyname("hw.sensors.step_slots", slot, &len, NULL, 0) != 0 || len != sizeof(slot)) return 0;
	double into = fmod(mach_absolute_time() * ticks_to_s, STEP_SLOT_S);     /* how old the newest slot is */
	int n = 0;
	for (int i = 0; i < STEP_SLOTS; i++) {
		double newer = i == 0 ? 0 : into + (i - 1) * STEP_SLOT_S, older = into + i * STEP_SLOT_S, middle = (newer + older) / 2;
		if (middle <= s1 && middle >= s2) n += slot[i];
		else if (i == 0 && s2 <= 0 && s1 > 0) n += slot[i];     /* (the one going on, for a start within it) */
	}
	return n;
}

@interface HKPedometerData : CMPedometerData { @public NSDate *from, *to; int steps; double cadence; } @end
@implementation HKPedometerData
- (id)copyWithZone:(NSZone *)zone { (void)zone; return self; }
- (NSDate *)startDate { return from; }
- (NSDate *)endDate { return to; }
- (NSNumber *)numberOfSteps { return @(steps); }
- (NSNumber *)distance { return @(steps * STEP_M); }
- (NSNumber *)floorsAscended { return nil; }
- (NSNumber *)floorsDescended { return nil; }
- (NSNumber *)currentCadence { return cadence > 0 ? @(cadence) : nil; }                 /* steps a second */
- (NSNumber *)currentPace { return cadence > 0 ? @(1 / (cadence * STEP_M)) : nil; }     /* seconds a metre */
- (NSNumber *)averageActivePace { return nil; }
- (NSString *)description { return [NSString stringWithFormat:@"%d steps from %@ to %@ (hakios)", steps, from, to]; }
@end

@interface HKActivity : CMMotionActivity { @public int kind; NSDate *since; CMMotionActivityConfidence sure; } @end
@implementation HKActivity
- (id)copyWithZone:(NSZone *)zone { (void)zone; return self; }
- (CMMotionActivityConfidence)confidence { return sure; }
- (NSDate *)startDate { return since; }
- (BOOL)unknown { return kind == 0; }
- (BOOL)stationary { return kind == 1; }
- (BOOL)walking { return kind == 2; }
- (BOOL)running { return kind == 3; }
- (BOOL)automotive { return NO; }
- (BOOL)cycling { return NO; }
- (NSString *)description
{
	static const char *const names[] = { "unknown", "stationary", "walking", "running" };
	return [NSString stringWithFormat:@"%s since %@ (hakios)", names[kind], since];
}
@end

/* one look a second at the steps, for the pedometer and the activity alike */
@interface HKStepWatch : NSObject
{
@public
	dispatch_source_t timer;
	int first, before, told, last[6];       /* the hub's count at the start; what the past before it held; the last looks */
	unsigned own_first, looks;
	bool hub, on;
	int kind;
	NSDate *from, *since;
}
@end
@implementation HKStepWatch
- (void)dealloc { if (timer) dispatch_source_cancel(timer); if (on) unwant(); }
@end

static void watch_stop(HKStepWatch *w)
{
	if (w == nil) return;
	if (w->timer) { dispatch_source_cancel(w->timer); w->timer = nil; }
	if (w->on) unwant();
	w->on = false;
}

static int watch_steps(HKStepWatch *w)
{
	int hub = hub_steps();
	pthread_mutex_lock(&lock);
	unsigned mine = own.steps;
	pthread_mutex_unlock(&lock);
	if (hub >= 0 && !w->hub) {      /* (the hub's first word since the start: from here on it is the hub that counts) */
		w->hub = true;
		w->before += (int)(mine - w->own_first);
		w->first = hub;
	}
	return w->before + (w->hub ? hub - w->first : (int)(mine - w->own_first));
}

static void watch_start(HKStepWatch *w, NSDate *from, void (^look)(int steps, double cadence))
{
	watch_stop(w);
	want(0.02);
	w->on = true;
	w->from = from ?: [NSDate date];
	w->looks = 0;
	w->told = -1;
	w->kind = -1;
	int hub = hub_steps();
	w->hub = hub >= 0;
	w->first = hub;
	pthread_mutex_lock(&lock);
	w->own_first = own.steps;
	pthread_mutex_unlock(&lock);
	double ago = -[w->from timeIntervalSinceNow];
	w->before = w->hub && ago > 2 ? slot_steps(ago, 0) : 0;
	__weak HKStepWatch *weak = w;
	dispatch_source_t t = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_global_queue(QOS_CLASS_UTILITY, 0));
	dispatch_source_set_timer(t, dispatch_time(DISPATCH_TIME_NOW, 200000000ll), 1000000000ull, 100000000ull);
	dispatch_source_set_event_handler(t, ^{
		HKStepWatch *me_ = weak;
		if (me_ == nil) return;
		int n = watch_steps(me_);
		unsigned k = me_->looks++, back = k < 5 ? k : 5;
		me_->last[k % 6] = n;
		look(n, back ? (n - me_->last[(k - back) % 6]) / (double)back : 0);
	});
	w->timer = t;
	dispatch_resume(t);
}

static const void *watch_key = &watch_key;
static HKStepWatch *watch_of(id self)
{
	HKStepWatch *w = objc_getAssociatedObject(self, watch_key);
	if (w == nil) { w = [[HKStepWatch alloc] init]; objc_setAssociatedObject(self, watch_key, w, OBJC_ASSOCIATION_RETAIN_NONATOMIC); }
	return w;
}

static HKPedometerData *ped_data(NSDate *from, NSDate *to, int steps, double cadence)
{
	HKPedometerData *d = [HKPedometerData alloc];
	d->from = from; d->to = to; d->steps = steps; d->cadence = cadence;
	return d;
}

static void plain_init(Class c)
{
	put(c, "init", ^id(id self) {
		struct objc_super sup = { self, [NSObject class] };
		return ((id (*)(struct objc_super *, SEL))objc_msgSendSuper)(&sup, @selector(init));
	}, "@@:");
	plain_dealloc(c);
}

static void hook_pedometer(void)
{
	Class c = objc_getClass("CMPedometer");
	if (c == Nil) return;
	const char *yes[] = { "isStepCountingAvailable", "isDistanceAvailable", "isPaceAvailable", "isCadenceAvailable" };
	const char *no[] = { "isFloorCountingAvailable", "isPedometerEventTrackingAvailable" };
	for (int i = 0; i < 4; i++) put_class(c, yes[i], ^BOOL(id self) { (void)self; return YES; }, "B@:");
	for (int i = 0; i < 2; i++) put_class(c, no[i], ^BOOL(id self) { (void)self; return NO; }, "B@:");
	put_class(c, "authorizationStatus", ^NSInteger(id self) { (void)self; return CMAuthorizationStatusAuthorized; }, "q@:");
	plain_init(c);
	put(c, "startPedometerUpdatesFromDate:withHandler:", ^void(id self, NSDate *from, CMPedometerHandler h) {
		if (h == nil) return;
		CMPedometerHandler handler = [h copy];
		HKStepWatch *w = watch_of(self);
		__weak HKStepWatch *weak = w;
		NSDate *start = from ?: [NSDate date];
		say("CMPedometer: updates asked for (%s)", hub_steps() >= 0 ? "the hub counts" : "the hub has told no step yet: counted here");
		watch_start(w, start, ^(int n, double cadence) {
			HKStepWatch *me_ = weak;
			if (me_ == nil || n == me_->told) return;
			me_->told = n;
			handler(ped_data(start, [NSDate date], n, cadence), nil);
		});
	}, "v@:@@?");
	put(c, "stopPedometerUpdates", ^void(id self) { watch_stop(objc_getAssociatedObject(self, watch_key)); }, "v@:");
	put(c, "queryPedometerDataFromDate:toDate:withHandler:", ^void(id self, NSDate *from, NSDate *to, CMPedometerHandler h) {
		(void)self;
		if (h == nil) return;
		CMPedometerHandler handler = [h copy];
		dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
			NSDate *a = from ?: [NSDate date], *b = to ?: [NSDate date];
			handler(ped_data(a, b, slot_steps(-[a timeIntervalSinceNow], -[b timeIntervalSinceNow]), 0), nil);
		});
	}, "v@:@@@?");
	stub_rest(c);
}

static int activity_kind(double cadence)
{
	pthread_mutex_lock(&lock);
	double still = own.last_t - own.still_since;
	pthread_mutex_unlock(&lock);
	return cadence > 2.4 ? 3 : cadence > 0.5 ? 2 : still > 2 ? 1 : 0;
}

static HKActivity *activity(int kind, NSDate *since)
{
	HKActivity *a = [HKActivity alloc];
	a->kind = kind; a->since = since;
	a->sure = kind == 0 ? CMMotionActivityConfidenceLow : kind == 1 ? CMMotionActivityConfidenceHigh : CMMotionActivityConfidenceMedium;
	return a;
}

static void hook_activity(void)
{
	Class c = objc_getClass("CMMotionActivityManager");
	if (c == Nil) return;
	put_class(c, "isActivityAvailable", ^BOOL(id self) { (void)self; return YES; }, "B@:");
	put_class(c, "authorizationStatus", ^NSInteger(id self) { (void)self; return CMAuthorizationStatusAuthorized; }, "q@:");
	plain_init(c);
	put(c, "startActivityUpdatesToQueue:withHandler:", ^void(id self, NSOperationQueue *q, CMMotionActivityHandler h) {
		if (h == nil) return;
		CMMotionActivityHandler handler = [h copy];
		NSOperationQueue *queue = q ?: [NSOperationQueue mainQueue];
		HKStepWatch *w = watch_of(self);
		__weak HKStepWatch *weak = w;
		say("CMMotionActivityManager: updates asked for");
		watch_start(w, nil, ^(int n, double cadence) {
			(void)n;
			HKStepWatch *me_ = weak;
			if (me_ == nil) return;
			int kind = activity_kind(cadence);
			if (kind == me_->kind) return;
			me_->kind = kind;
			me_->since = [NSDate date];
			HKActivity *a = activity(kind, me_->since);
			[queue addOperationWithBlock:^{ handler(a); }];
		});
	}, "v@:@@?");
	put(c, "stopActivityUpdates", ^void(id self) { watch_stop(objc_getAssociatedObject(self, watch_key)); }, "v@:");
	put(c, "queryActivityStartingFromDate:toDate:toQueue:withHandler:",
	    ^void(id self, NSDate *from, NSDate *to, NSOperationQueue *q, CMMotionActivityQueryHandler h) {
		(void)from; (void)to;
		if (h == nil) return;
		CMMotionActivityQueryHandler handler = [h copy];
		/* (no history is kept: what is going on now, where that is known) */
		HKStepWatch *w = objc_getAssociatedObject(self, watch_key);
		NSArray *known = w != nil && w->kind >= 0 && w->since != nil ? @[ activity(w->kind, w->since) ] : @[];
		[(q ?: [NSOperationQueue mainQueue]) addOperationWithBlock:^{ handler(known, nil); }];
	}, "v@:@@@@?");
	stub_rest(c);
}
