#include "SkySentinelOptions.h"
#include "SkySentinelCorePlugin.h"

SkySentinelOptions::SkySentinelOptions(SkySentinelCorePlugin* plugin, QObject* parent)
    : QGCOptions(parent),
      plugin_(plugin),
      flyViewOptions_(new SkySentinelFlyViewOptions(this, this)) {}
