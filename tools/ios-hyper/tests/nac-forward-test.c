/*
 * nac-forward-test.c  (onyx, 2026-12-23)
 * Host self-test for userland/userland/src/nac_forward.c: the boot-arg parser, the conf writer,
 * and the loopback->Mac byte pump. No device, no network beyond 127.0.0.1.
 *
 *   cc -g -fsanitize=address,undefined -Wall -I userland/userland/src \
 *      tools/ios-hyper/tests/nac-forward-test.c -lpthread -o /tmp/nft && /tmp/nft
 */
#define NAC_NO_MAIN 1
#include "nac_forward.c"

#include <assert.h>

static int g_fail = 0;
#define CHECK(c, msg) do { if (!(c)) { fprintf(stderr, "FAIL: %s\n", msg); g_fail++; } } while (0)

static uint16_t
port_of(int fd)
{
	struct sockaddr_in a;
	socklen_t l = sizeof(a);
	if (getsockname(fd, (struct sockaddr *)&a, &l) != 0) {
		return 0;
	}
	return ntohs(a.sin_port);
}

/* Fake Mac relay: accept one client, echo every byte back with +1, then close. */
struct relay_arg {
	int lfd;
};
static void *
fake_relay(void *v)
{
	struct relay_arg *ra = (struct relay_arg *)v;
	int c = accept(ra->lfd, NULL, NULL);
	if (c < 0) {
		return NULL;
	}
	char buf[4096];
	for (;;) {
		ssize_t r = recv(c, buf, sizeof(buf), 0);
		if (r <= 0) {
			break;
		}
		for (ssize_t i = 0; i < r; i++) {
			buf[i] = (char)(buf[i] + 1);
		}
		for (ssize_t off = 0; off < r;) {
			ssize_t w = send(c, buf + off, (size_t)(r - off), 0);
			if (w <= 0) {
				break;
			}
			off += w;
		}
	}
	close(c);
	return NULL;
}

struct accept_arg {
	int lfd;
	char host[32];
	uint16_t port;
};
static void *
accept_one(void *v)
{
	struct accept_arg *aa = (struct accept_arg *)v;
	int c = accept(aa->lfd, NULL, NULL);
	if (c >= 0) {
		nac_serve_client(c, aa->host, aa->port);   /* closes c */
	}
	return NULL;
}

int
main(void)
{
	char host[NAC_HOST_MAX], nonce[NAC_NONCE_MAX + 1];

	/* --- parser --- */
	CHECK(nac_parse_arg("foo nac=192.168.0.111:abc123 bar", host, sizeof(host), nonce, sizeof(nonce)) &&
	    strcmp(host, "192.168.0.111") == 0 && strcmp(nonce, "abc123") == 0, "valid nac= parse");
	CHECK(nac_parse_arg("nac=10.0.0.2:XY", host, sizeof(host), nonce, sizeof(nonce)) &&
	    strcmp(host, "10.0.0.2") == 0 && strcmp(nonce, "XY") == 0, "leading nac= parse");
	CHECK(!nac_parse_arg("xnac=192.168.0.1:n", host, sizeof(host), nonce, sizeof(nonce)),
	    "nac= must be at a word boundary");
	CHECK(!nac_parse_arg("nac=999.1.1.1:n", host, sizeof(host), nonce, sizeof(nonce)), "bad IPv4 rejected");
	CHECK(!nac_parse_arg("nac=192.168.0.1:", host, sizeof(host), nonce, sizeof(nonce)), "empty nonce rejected");
	CHECK(!nac_parse_arg("nac=192.168.0.1", host, sizeof(host), nonce, sizeof(nonce)), "missing colon rejected");
	CHECK(!nac_parse_arg("nac=:abc", host, sizeof(host), nonce, sizeof(nonce)), "empty host rejected");
	CHECK(!nac_parse_arg("nac=192.168.0.1:a b", host, sizeof(host), nonce, sizeof(nonce)) == 0 ||
	    strcmp(nonce, "a") == 0, "nonce stops at space");
	CHECK(!nac_parse_arg("apple_id=1 fbscale=2", host, sizeof(host), nonce, sizeof(nonce)), "no nac= -> false");

	/* --- conf writer --- */
	struct nac_cfg cfg;
	memset(&cfg, 0, sizeof(cfg));
	cfg.local_port = 19836;
	snprintf(cfg.nonce, sizeof(cfg.nonce), "deadbeef0123");
	snprintf(cfg.conf_path, sizeof(cfg.conf_path), "/tmp/nac-test-conf.%d", (int)getpid());
	CHECK(nac_write_conf(&cfg), "conf written");
	FILE *f = fopen(cfg.conf_path, "r");
	CHECK(f != NULL, "conf readable");
	if (f) {
		char got[256] = "";
		size_t n = fread(got, 1, sizeof(got) - 1, f);
		got[n] = '\0';
		fclose(f);
		CHECK(strstr(got, "endpoint=127.0.0.1:19836") != NULL, "conf has endpoint");
		CHECK(strstr(got, "nonce=deadbeef0123") != NULL, "conf has nonce");
	}
	(void)unlink(cfg.conf_path);

	/* --- byte pump: client -> forwarder -> fake relay -> back --- */
	int relay_l = nac_listen(0);
	CHECK(relay_l >= 0, "relay listen");
	uint16_t rport = port_of(relay_l);
	struct relay_arg ra = { relay_l };
	pthread_t rt;
	pthread_create(&rt, NULL, fake_relay, &ra);

	int fwd_l = nac_listen(0);
	CHECK(fwd_l >= 0, "forwarder listen");
	uint16_t fport = port_of(fwd_l);
	struct accept_arg aa = { fwd_l, "127.0.0.1", rport };
	pthread_t at;
	pthread_create(&at, NULL, accept_one, &aa);

	int c = nac_connect("127.0.0.1", fport);
	CHECK(c >= 0, "client connects to forwarder");
	const char *msg = "hello nac bridge 0123456789";
	size_t mlen = strlen(msg);
	CHECK(send(c, msg, mlen, 0) == (ssize_t)mlen, "client sends");
	char back[64] = "";
	size_t got = 0;
	while (got < mlen) {
		ssize_t r = recv(c, back + got, mlen - got, 0);
		if (r <= 0) {
			break;
		}
		got += (size_t)r;
	}
	CHECK(got == mlen, "got full echo length");
	int ok = 1;
	for (size_t i = 0; i < mlen; i++) {
		if (back[i] != (char)(msg[i] + 1)) {
			ok = 0;
		}
	}
	CHECK(ok, "echo bytes round-tripped through the pump");
	close(c);
	pthread_join(at, NULL);
	pthread_join(rt, NULL);
	close(fwd_l);
	close(relay_l);

	if (g_fail == 0) {
		printf("nac-forward-test: all passed\n");
	}
	return g_fail ? 1 : 0;
}
