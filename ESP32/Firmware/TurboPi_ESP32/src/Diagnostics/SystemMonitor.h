#pragma once
#include "../Config/SharedData.h"
namespace Diagnostics {
void begin();
void publishTask(Shared::TaskId id, const Shared::TaskHealth& health);
void update();
}
