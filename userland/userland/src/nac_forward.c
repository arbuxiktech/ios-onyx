/*
 * nac_forward.c  (onyx, 2026-12-23)
 *
 * The phone side of the one-time Apple ID "NAC" signature step. The sign-in hooks in
 * libhakios-icloud.dylib will ask a signer at 127.0.0.1:<LOCAL_PORT> (they insist on loopback),
 * but the real signer runs on the user's Mac/Hackintosh. This tiny program bridges the two:
 *
 *   - It reads boot-arg  nac=<host>:<nonce>  (the Mac's LAN address and a shared one-time tag).
 *   - Without that boot-arg it removes /private/var/hakios_sapd/nac_signer.conf and exits 0,
 *     so an ordinary boot never points the hooks at a signer that is not there.
 *   - With it, it writes that conf (endpoint=127.0.0.1:<LOCAL_PORT>, nonce=<nonce>), listens on
 *     127.0.0.1:<LOCAL_PORT>, and forwards each connection, byte for byte, to the Mac at
 *     <host>:<REMOTE_PORT>. It never reads or changes what flows through: it is a pipe.
 *
 * It carries the signing challenge, not the password: the password is checked by Apple over SRP
 * and never reaches this path. One-time, on the user's own LAN.
 *
 * Builds for the phone (arm64e) and, with --test, on the host for the self-test in
 * tools/ios-hyper/tests/nac-forward-test.c.
 */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif

#define NAC_LOCAL_PORT   19836
#define NAC_REMOTE_PORT  19836
#define NAC_CONF_DIR     "/private/var/hakios_sapd"
#define NAC_CONF_PATH    NAC_CONF_DIR "/nac_signer.conf"
#define NAC_HOST_MAX     64
#define NAC_NONCE_MAX    128

/* Config for this run (filled from the boot-arg, or from argv in --test). */
struct nac_cfg {
	char     host[NAC_HOST_MAX];   /* the Mac's LAN IPv4 */
	char     nonce[NAC_NONCE_MAX + 1];
	uint16_t local_port;
	uint16_t remote_port;
	char     conf_path[256];
};

/* Parse "nac=<host>:<nonce>" out of a kern.bootargs-style string. host is an IPv4 literal
 * (no ':'), nonce is safe ASCII after the single ':'. Returns true only on a whole, valid pair. */
static bool
nac_parse_arg(const char *args, char *host, size_t host_cap, char *nonce, size_t nonce_cap)
{
	if (args == NULL) {
		return false;
	}
	const char *p = NULL;
	/* match " nac=" or a leading "nac=" */
	for (const char *s = args; (s = strstr(s, "nac=")) != NULL; s++) {
		if (s == args || s[-1] == ' ') {
			p = s + 4;
			break;
		}
	}
	if (p == NULL) {
		return false;
	}
	const char *end = p;
	while (*end != '\0' && *end != ' ') {
		end++;
	}
	const char *colon = NULL;
	for (const char *q = p; q < end; q++) {
		if (*q == ':') {
			colon = q;
			break;
		}
	}
	if (colon == NULL || colon == p || colon + 1 >= end) {
		return false;
	}
	size_t hlen = (size_t)(colon - p);
	size_t nlen = (size_t)(end - (colon + 1));
	if (hlen == 0u || hlen >= host_cap || nlen == 0u || nlen >= nonce_cap) {
		return false;
	}
	/* host: digits and dots only, and a parseable IPv4 */
	for (size_t i = 0u; i < hlen; i++) {
		char c = p[i];
		if ((c < '0' || c > '9') && c != '.') {
			return false;
		}
	}
	memcpy(host, p, hlen);
	host[hlen] = '\0';
	struct in_addr tmp;
	if (inet_pton(AF_INET, host, &tmp) != 1) {
		return false;
	}
	/* nonce: safe printable ASCII, no space or control */
	for (size_t i = 0u; i < nlen; i++) {
		unsigned char c = (unsigned char)colon[1 + i];
		if (c <= 0x20u || c >= 0x7fu) {
			return false;
		}
	}
	memcpy(nonce, colon + 1, nlen);
	nonce[nlen] = '\0';
	return true;
}

static bool
nac_write_conf(const struct nac_cfg *cfg)
{
	char tmp[256];
	int n = snprintf(tmp, sizeof(tmp), "%s.new", cfg->conf_path);
	if (n <= 0 || (size_t)n >= sizeof(tmp)) {
		return false;
	}
	int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0644);
	if (fd < 0) {
		return false;
	}
	char body[256];
	int bn = snprintf(body, sizeof(body), "endpoint=127.0.0.1:%u\nnonce=%s\n",
	    (unsigned)cfg->local_port, cfg->nonce);
	bool ok = (bn > 0 && (size_t)bn < sizeof(body));
	for (int off = 0; ok && off < bn;) {
		ssize_t w = write(fd, body + off, (size_t)(bn - off));
		if (w > 0) {
			off += (int)w;
		} else if (w < 0 && errno == EINTR) {
			continue;
		} else {
			ok = false;
		}
	}
	if (fsync(fd) != 0) {
		ok = false;
	}
	close(fd);
	if (!ok) {
		(void)unlink(tmp);
		return false;
	}
	(void)chmod(tmp, 0644);
	if (rename(tmp, cfg->conf_path) != 0) {
		(void)unlink(tmp);
		return false;
	}
	return true;
}

/* Copy bytes one way until end-of-stream or error; then half-close the far side's write. */
struct nac_dir {
	int from;
	int to;
};

static void *
nac_pump(void *arg)
{
	struct nac_dir *d = (struct nac_dir *)arg;
	char buf[8192];
	for (;;) {
		ssize_t r = recv(d->from, buf, sizeof(buf), 0);
		if (r < 0 && errno == EINTR) {
			continue;
		}
		if (r <= 0) {
			break;
		}
		for (ssize_t off = 0; off < r;) {
			ssize_t w = send(d->to, buf + off, (size_t)(r - off), 0);
			if (w > 0) {
				off += w;
			} else if (w < 0 && errno == EINTR) {
				continue;
			} else {
				goto done;
			}
		}
	}
done:
	(void)shutdown(d->to, SHUT_WR);
	(void)shutdown(d->from, SHUT_RD);
	return NULL;
}

static int
nac_connect(const char *host, uint16_t port)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) {
		return -1;
	}
	struct sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(port);
	if (inet_pton(AF_INET, host, &a.sin_addr) != 1) {
		close(fd);
		return -1;
	}
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) != 0) {
		close(fd);
		return -1;
	}
	return fd;
}

/* One client: open a link to the Mac, pump both ways, close both. */
static void
nac_serve_client(int cfd, const char *host, uint16_t port)
{
	int rfd = nac_connect(host, port);
	if (rfd < 0) {
		close(cfd);
		return;
	}
	struct nac_dir up = { cfd, rfd };
	struct nac_dir down = { rfd, cfd };
	pthread_t th;
	if (pthread_create(&th, NULL, nac_pump, &down) == 0) {
		nac_pump(&up);
		pthread_join(th, NULL);
	}
	close(rfd);
	close(cfd);
}

static int
nac_listen(uint16_t port)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) {
		return -1;
	}
	int one = 1;
	(void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	struct sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(port);
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);   /* loopback only: nothing off-device reaches it */
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(fd, 8) != 0) {
		close(fd);
		return -1;
	}
	return fd;
}

static int
nac_run(const struct nac_cfg *cfg)
{
	if (!nac_write_conf(cfg)) {
		fprintf(stderr, "[nac_forward] could not write %s\n", cfg->conf_path);
		return 2;
	}
	int lfd = nac_listen(cfg->local_port);
	if (lfd < 0) {
		fprintf(stderr, "[nac_forward] cannot listen on 127.0.0.1:%u\n", (unsigned)cfg->local_port);
		return 3;
	}
	fprintf(stderr, "[nac_forward] 127.0.0.1:%u -> %s:%u ready\n",
	    (unsigned)cfg->local_port, cfg->host, (unsigned)cfg->remote_port);
	int fd = open("/dev/console", O_WRONLY | O_APPEND | O_NOCTTY | O_CLOEXEC);
	if (fd >= 0) {
		(void)write(fd, "hakios: save: apple: Mac signer bridge ready\n", 45);
		close(fd);
	}
	for (;;) {
		int cfd = accept(lfd, NULL, NULL);
		if (cfd < 0) {
			if (errno == EINTR) {
				continue;
			}
			break;
		}
		nac_serve_client(cfd, cfg->host, cfg->remote_port);
	}
	close(lfd);
	return 0;
}

#ifdef __APPLE__
static bool
nac_bootargs(char *out, size_t cap)
{
	size_t n = cap - 1u;
	if (sysctlbyname("kern.bootargs", out, &n, NULL, 0) != 0) {
		return false;
	}
	out[n < cap ? n : cap - 1u] = '\0';
	return true;
}
#endif

#ifndef NAC_NO_MAIN
int
main(int argc, char **argv)
{
	signal(SIGPIPE, SIG_IGN);
	struct nac_cfg cfg;
	memset(&cfg, 0, sizeof(cfg));
	cfg.local_port = NAC_LOCAL_PORT;
	cfg.remote_port = NAC_REMOTE_PORT;
	snprintf(cfg.conf_path, sizeof(cfg.conf_path), "%s", NAC_CONF_PATH);

	/* --test <local_port> <remote_host> <remote_port> <nonce> <conf_path>: host self-test, no bootargs */
	if (argc >= 7 && strcmp(argv[1], "--test") == 0) {
		cfg.local_port = (uint16_t)atoi(argv[2]);
		snprintf(cfg.host, sizeof(cfg.host), "%s", argv[3]);
		cfg.remote_port = (uint16_t)atoi(argv[4]);
		snprintf(cfg.nonce, sizeof(cfg.nonce), "%s", argv[5]);
		snprintf(cfg.conf_path, sizeof(cfg.conf_path), "%s", argv[6]);
		return nac_run(&cfg);
	}

	char args[4096] = "";
	bool have_args = false;
#ifdef __APPLE__
	have_args = nac_bootargs(args, sizeof(args));
#endif
	if (!have_args || !nac_parse_arg(args, cfg.host, sizeof(cfg.host), cfg.nonce, sizeof(cfg.nonce))) {
		/* no Mac signer asked for: make sure the hooks are not pointed at a dead endpoint */
		(void)unlink(cfg.conf_path);
		fprintf(stderr, "[nac_forward] no nac= boot-arg: nothing to do\n");
		return 0;
	}
	(void)mkdir(NAC_CONF_DIR, 0755);
	return nac_run(&cfg);
}
#endif /* NAC_NO_MAIN */
