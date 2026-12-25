#include "sky_sentinel_gcs/core/Application.hpp"

int main(int argc, char** argv) {
  sky_sentinel_gcs::core::Application app;
  return app.run(argc, argv);
}
