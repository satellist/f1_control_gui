/* 雙擊就能開 F1TENTH 控制台的小啟動器（Nautilus 不會執行資料夾裡的 .desktop / .sh）。
 * 會執行與自己同一層的 f1tenth-main/start_gui.sh。
 * 編譯：gcc -O2 -o "F1TENTH控制台" launcher.c */
#include <libgen.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

int main(void) {
    char self[PATH_MAX];
    ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);
    if (n < 0) { perror("readlink"); return 1; }
    self[n] = '\0';
    char script[PATH_MAX];
    snprintf(script, sizeof(script), "%s/f1tenth-main/start_gui.sh", dirname(self));
    if (access(script, X_OK) != 0) { perror(script); return 1; }
    setsid();
    execl("/bin/bash", "bash", script, (char *)NULL);
    perror("execl");
    return 1;
}
