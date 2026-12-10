#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <iostream>
#include <pthread.h>

namespace
{
volatile std::sig_atomic_t shutdown_requested = 0;

void request_shutdown(int)
{
  shutdown_requested = 1;
}

// WSL GPU rendering (GALLIUM_DRIVER=d3d12): Mesa unloads the D3D12 runtime when
// the sensor render engine is torn down, while a libd3d12core worker thread is
// still running, so Server::Stop crashes with SIGSEGV. Keep the runtime mapped
// until the process exits.
void pin_d3d12_runtime()
{
  const char *driver = std::getenv("GALLIUM_DRIVER");
  if (driver == nullptr || std::strcmp(driver, "d3d12") != 0)
  {
    return;
  }
  for (const char *library : {"libd3d12core.so", "libd3d12.so"})
  {
    if (dlopen(library, RTLD_LAZY | RTLD_NODELETE) == nullptr)
    {
      std::cerr << "Cannot pin " << library << ": " << dlerror() << '\n';
    }
  }
}
}

int main(int argc, char **argv)
{
  if (argc != 3)
  {
    std::cerr << "Usage: eyetoarm_gz_server WORLD PHYSICS_ENGINE\n";
    return 2;
  }
  pin_d3d12_runtime();

  // Block signals before Gazebo starts worker threads. The owning thread
  // handles shutdown synchronously instead of running Stop in a signal handler.
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  const int mask_error = pthread_sigmask(SIG_BLOCK, &signals, nullptr);
  if (mask_error != 0)
  {
    std::cerr << "Cannot block shutdown signals: " << std::strerror(mask_error) << '\n';
    return 1;
  }

  gz::sim::ServerConfig config;
  if (!config.SetSdfFile(argv[1]))
  {
    std::cerr << "Cannot load Gazebo world: " << argv[1] << '\n';
    return 1;
  }
  config.SetPhysicsEngine(argv[2]);
  gz::sim::Server server(config);
  // Gazebo installs its own handlers at construction. Guard against a
  // library thread that later unblocks SIGINT or SIGTERM.
  struct sigaction action{};
  action.sa_handler = request_shutdown;
  sigemptyset(&action.sa_mask);
  if (sigaction(SIGINT, &action, nullptr) != 0 || sigaction(SIGTERM, &action, nullptr) != 0)
  {
    std::cerr << "Cannot install shutdown handlers: " << std::strerror(errno) << '\n';
    return 1;
  }
  if (!server.Run(false, 0, false))
  {
    std::cerr << "Cannot start Gazebo server\n";
    return 1;
  }

  while (server.Running() && !shutdown_requested)
  {
    const timespec interval{0, 100000000};
    if (sigtimedwait(&signals, nullptr, &interval) >= 0)
    {
      break;
    }
    if (errno != EAGAIN && errno != EINTR)
    {
      std::cerr << "Cannot wait for shutdown signal: " << std::strerror(errno) << '\n';
      server.Stop();
      return 1;
    }
  }
  std::cerr << "Gazebo server shutting down\n";
  server.Stop();
  return 0;
}
