#include <aibase/source/xengine/nrhal_define.h>

#include <iostream>

extern "C" {
SYM_EXPORT bool get_incbin(std::string &name, struct IncbinInfo &info);
}