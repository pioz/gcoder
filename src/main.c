#include "cli.h"
#include "platform.h"
#include "viewer.h"

int main(int argc, char **argv)
{
    argv = platform_start(&argc, argv);
    return cli_main(argc, argv, stdout, stderr, viewer_run);
}
