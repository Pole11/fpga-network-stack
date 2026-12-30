// Only the wiring of the porting layers that are not written yet: with MRC_SHELL_ALLOW_TODO the compiler checks every stream
// between the shell, the processes and the engine. Nothing runs, the processes are empty
#define MRC_SHELL_ALLOW_TODO

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/shells/reconic/mrc_reconic.hpp"
#include "mrc_transport_protocol/shells/corundum/mrc_corundum.hpp"
#include "mrc_transport_protocol/shells/opennic/mrc_opennic.hpp"

int runShellWiringTest()
{
    const bool built = &mrc_reconic<DATA_WIDTH, 0> && &mrc_corundum<DATA_WIDTH, 0> && &mrc_opennic<DATA_WIDTH, 0>;
    return built ? 0 : 1;
}
