/* cc -fsanitize=address,undefined workbench/movie_look_test.c && ./a.out FILE...: movie_look.h on real files, then on broken ones */
#include "../components/camera/src/movie_look.h"
#include <assert.h>
int
main(int argc, char **argv)
{
	char line[160], path[] = "/tmp/movie-look-XXXXXX";
	int fd = mkstemp(path);
	static uint8_t all[1 << 20];

	assert(fd >= 0);
	for (int i = 1; i < argc; i++) {
		movie_look(argv[i], line, sizeof(line));
		printf("%s: %s\n", argv[i], line);
		FILE *f = fopen(argv[i], "rb");
		size_t n = f ? fread(all, 1, sizeof(all), f) : 0;
		if (f) fclose(f);
		srand(1);
		for (int k = 0; k < 3000 && n > 0; k++) {       /* cut short, and with bytes changed */
			size_t cut = k & 1 ? n : (size_t)rand() % n;
			static uint8_t bad[1 << 20];

			memcpy(bad, all, cut);
			for (int c = 0; c < k % 40 && cut > 0; c++) bad[(size_t)rand() % cut] = (uint8_t)rand();
			assert(ftruncate(fd, 0) == 0 && pwrite(fd, bad, cut, 0) == (ssize_t)cut);
			movie_look(path, line, k % 7 ? sizeof(line) : 9);
			assert(strlen(line) < sizeof(line));
		}
	}
	assert(ftruncate(fd, 0) == 0);
	movie_look(path, line, sizeof(line)); assert(strstr(line, "NOT FINISHED"));
	movie_look("/nonexistent", line, sizeof(line)); assert(!strcmp(line, "no file"));
	close(fd); unlink(path); puts("movie look ok");
	return 0;
}
