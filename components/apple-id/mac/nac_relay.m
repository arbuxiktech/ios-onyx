/*
 * nac_relay.m  (onyx, 2026-12-23)  --  runs on the user's Mac / Hackintosh, built there.
 *
 * The one-time Apple ID "NAC" (Absinthe) signature the phone cannot make for itself. The phone
 * sends a framed JSON request; this answers with the signature that macOS's AppleAccount.framework
 * (-[AAAbsintheSigner signatureForData:completion:]) produces using THIS Mac's Apple identity.
 *
 * It never receives the Apple ID password: only a challenge blob to sign. Use it once, during the
 * first sign-in, then quit it (Ctrl-C). It listens on your LAN so the phone can reach it.
 *
 * Build on the Mac (Terminal):
 *     clang -fobjc-arc -framework Foundation -o nac_relay nac_relay.m
 *     # if clang is missing, run:  xcode-select --install   then try again
 * Run (nonce is the tag baked into the phone image; the port must match, default 19836):
 *     ./nac_relay <nonce> [port]
 *
 * Wire protocol (both directions): 4-byte big-endian length, then JSON.
 *   in : {"op":"nac-sign","nonce":"<nonce>","request":<n>,"body":"<base64>"}
 *   out: {"nonce":"<nonce>","request":<n>,"signature":"<base64>"}
 */
#import <Foundation/Foundation.h>
#import <objc/message.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <dlfcn.h>

static NSData *
read_n(int fd, size_t n)
{
	NSMutableData *d = [NSMutableData dataWithLength:n];
	uint8_t *p = (uint8_t *)d.mutableBytes;
	size_t got = 0;
	while (got < n) {
		ssize_t r = recv(fd, p + got, n - got, 0);
		if (r <= 0) {
			return nil;
		}
		got += (size_t)r;
	}
	return d;
}

static BOOL
write_all(int fd, const void *buf, size_t n)
{
	const uint8_t *p = (const uint8_t *)buf;
	size_t off = 0;
	while (off < n) {
		ssize_t w = send(fd, p + off, n - off, 0);
		if (w <= 0) {
			return NO;
		}
		off += (size_t)w;
	}
	return YES;
}

/* Call -[AAAbsintheSigner signatureForData:completion:] synchronously. */
static NSData *
absinthe_sign(NSData *body)
{
	static Class cls = Nil;
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		(void)dlopen("/System/Library/PrivateFrameworks/AppleAccount.framework/AppleAccount", RTLD_NOW);
		cls = NSClassFromString(@"AAAbsintheSigner");
	});
	if (cls == Nil) {
		fprintf(stderr, "AAAbsintheSigner not found: is this macOS with AppleAccount.framework?\n");
		return nil;
	}
	id signer = [[cls alloc] init];
	if (signer == nil) {
		return nil;
	}
	__block NSData *out = nil;
	dispatch_semaphore_t sem = dispatch_semaphore_create(0);
	SEL sel = NSSelectorFromString(@"signatureForData:completion:");
	if (![signer respondsToSelector:sel]) {
		fprintf(stderr, "signatureForData:completion: not available on this macOS\n");
		return nil;
	}
	void (^completion)(NSData *, NSError *) = ^(NSData *sig, NSError *err) {
		if (err != nil) {
			fprintf(stderr, "sign error: domain=%s code=%ld\n", err.domain.UTF8String, (long)err.code);
		}
		out = sig;
		dispatch_semaphore_signal(sem);
	};
	void (*msg)(id, SEL, NSData *, void (^)(NSData *, NSError *)) =
	    (void (*)(id, SEL, NSData *, void (^)(NSData *, NSError *)))objc_msgSend;
	msg(signer, sel, body, completion);
	if (dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, 20LL * NSEC_PER_SEC)) != 0) {
		fprintf(stderr, "sign timed out\n");
		return nil;
	}
	return out;
}

static void
serve(int cfd, NSString *nonce)
{
	NSData *lenD = read_n(cfd, 4);
	if (lenD == nil) {
		return;
	}
	uint32_t len = ntohl(*(const uint32_t *)lenD.bytes);
	if (len == 0 || len > 2u * 1024u * 1024u) {
		return;
	}
	NSData *reqD = read_n(cfd, len);
	if (reqD == nil) {
		return;
	}
	id obj = [NSJSONSerialization JSONObjectWithData:reqD options:0 error:nil];
	if (![obj isKindOfClass:[NSDictionary class]]) {
		return;
	}
	NSDictionary *req = (NSDictionary *)obj;
	NSString *rn = req[@"nonce"];
	NSNumber *rid = req[@"request"];
	NSString *b64 = req[@"body"];
	if (![rn isKindOfClass:[NSString class]] || ![rn isEqualToString:nonce]) {
		fprintf(stderr, "rejected: wrong nonce\n");
		return;
	}
	if (![rid isKindOfClass:[NSNumber class]] || ![b64 isKindOfClass:[NSString class]]) {
		return;
	}
	NSData *body = [[NSData alloc] initWithBase64EncodedString:b64 options:0];
	if (body == nil || body.length == 0) {
		return;
	}
	NSData *sig = absinthe_sign(body);
	if (sig == nil || sig.length == 0) {
		fprintf(stderr, "no signature produced\n");
		return;
	}
	NSDictionary *rep = @{
		@"nonce": nonce,
		@"request": rid,
		@"signature": [sig base64EncodedStringWithOptions:0],
	};
	NSData *repD = [NSJSONSerialization dataWithJSONObject:rep options:0 error:nil];
	if (repD == nil) {
		return;
	}
	uint32_t repLen = htonl((uint32_t)repD.length);
	if (write_all(cfd, &repLen, 4) && write_all(cfd, repD.bytes, repD.length)) {
		fprintf(stderr, "signed request %s (%lu bytes)\n", rid.stringValue.UTF8String,
		    (unsigned long)sig.length);
	}
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		if (argc < 2) {
			fprintf(stderr, "usage: %s <nonce> [port]\n", argv[0]);
			return 1;
		}
		NSString *nonce = [NSString stringWithUTF8String:argv[1]];
		uint16_t port = (argc >= 3) ? (uint16_t)atoi(argv[2]) : 19836;

		int lfd = socket(AF_INET, SOCK_STREAM, 0);
		if (lfd < 0) {
			perror("socket");
			return 1;
		}
		int one = 1;
		setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
		struct sockaddr_in a;
		memset(&a, 0, sizeof(a));
		a.sin_family = AF_INET;
		a.sin_port = htons(port);
		a.sin_addr.s_addr = htonl(INADDR_ANY);   /* so the phone on the LAN can reach it */
		if (bind(lfd, (struct sockaddr *)&a, sizeof(a)) != 0) {
			perror("bind");
			return 1;
		}
		if (listen(lfd, 8) != 0) {
			perror("listen");
			return 1;
		}
		fprintf(stderr, "nac_relay: listening on port %u. Sign in on the phone now; Ctrl-C when done.\n",
		    (unsigned)port);
		for (;;) {
			int cfd = accept(lfd, NULL, NULL);
			if (cfd < 0) {
				continue;
			}
			serve(cfd, nonce);
			close(cfd);
		}
	}
	return 0;
}
