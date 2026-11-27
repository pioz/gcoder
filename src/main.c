#include "cli.h"
#include "viewer.h"

int main(int argc, char **argv)
{
    return cli_main(argc, argv, stdout, stderr, viewer_run);
}
