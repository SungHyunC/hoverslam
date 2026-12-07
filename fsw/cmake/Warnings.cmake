# Project-wide warning policy: GCC/Clang warnings as errors on our own targets.
# Third-party code (FetchContent, SYSTEM) is excluded.
function(hs_set_warnings target)
  target_compile_options(${target} PRIVATE
    -Wall -Wextra -Wpedantic
    -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast
    -Wnon-virtual-dtor -Woverloaded-virtual -Wcast-align
    -Wnull-dereference -Wdouble-promotion -Wformat=2 -Wimplicit-fallthrough)
  if(HS_WERROR)
    target_compile_options(${target} PRIVATE -Werror)
  endif()
endfunction()
