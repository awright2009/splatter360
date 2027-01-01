#include "splatter360/trainer.hpp"
#include <sstream>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <thread>
#endif
namespace s360 {
// Only machine-generated switches and relative artifact names appear here.
// The executable and working directory are passed separately, without a shell.
double runProcess(const Options &o, const fs::path &executable,
                  std::string label, std::string command, int failure) {
  auto begin = Clock::now();
  std::cerr << "Backend " << label << "...\n";
  const double timeoutMs = (label == "sam3" || label == "depth" || label == "labels")
                               ? 86400000. : 3600000.;
  auto log = o.preview / (label + ".log");
  auto program = fs::absolute(executable);
  int code = -1;
#ifdef _WIN32
  SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
  HANDLE file = CreateFileW(log.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &sa,
                            CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (file == INVALID_HANDLE_VALUE)
    throw Failure(7, "Cannot open backend log");
  STARTUPINFOW si{};
  si.cb = sizeof(si);
  si.dwFlags = STARTF_USESTDHANDLES;
  si.hStdError = si.hStdOutput = file;
  PROCESS_INFORMATION p{};
  std::wstring args = L"\"" + program.wstring() + L"\" " +
                      std::wstring(command.begin(), command.end());
  BOOL ok = CreateProcessW(program.c_str(), args.data(), nullptr, nullptr, TRUE,
                           CREATE_NO_WINDOW, nullptr,
                           fs::absolute(o.preview).c_str(), &si, &p);
  CloseHandle(file);
  if (!ok)
    throw Failure(7, "Failed to launch Backend");
  CloseHandle(p.hThread);
  while (WaitForSingleObject(p.hProcess, 200) == WAIT_TIMEOUT) {
    if (cancelled || ms(begin) > timeoutMs) {
      TerminateProcess(p.hProcess, 130);
      WaitForSingleObject(p.hProcess, 5000);
      break;
    }
  }
  DWORD rc;
  if (GetExitCodeProcess(p.hProcess, &rc))
    code = int(rc);
  CloseHandle(p.hProcess);
#else
  std::vector<std::string> parts{program.string()};
  std::istringstream in(command);
  for (std::string s; in >> s;)
    parts.push_back(s);
  std::vector<char *> args;
  for (auto &s : parts)
    args.push_back(s.data());
  args.push_back(nullptr);
  int fd = open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
  if (fd < 0)
    throw Failure(7, "Cannot open backend log");
  auto pid = fork();
  if (!pid) {
    if (chdir(o.preview.c_str()) || dup2(fd, 1) < 0 || dup2(fd, 2) < 0)
      _exit(127);
    close(fd);
    execv(program.c_str(), args.data());
    _exit(127);
  }
  close(fd);
  if (pid < 0)
    throw Failure(7, "Cannot launch Backend");
  for (;;) {
    int status;
    auto r = waitpid(pid, &status, WNOHANG);
    if (r == pid) {
      if (WIFEXITED(status))
        code = WEXITSTATUS(status);
      break;
    }
    if (r < 0 && errno != EINTR)
      break;
    if (cancelled || ms(begin) > timeoutMs)
      kill(pid, SIGKILL);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
#endif
  if (cancelled)
    throw Failure(130, "Cancelled");
  if (code)
    throw Failure(failure, "Backend failed, see " + utf8(log));
  return ms(begin);
}
double backend(const Options &o, std::string label, std::string command) {
  if (o.embeddedColmap) command = "--s360-sfm " + command;
  return runProcess(o, o.colmap, label, command, 5);
}
} // namespace s360
