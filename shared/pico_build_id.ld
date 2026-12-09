SECTIONS
{
    .note.gnu.build-id :
    {
        __pico_build_note = .;
        KEEP(*(.note.gnu.build-id))
    }
}
INSERT AFTER .rodata;
