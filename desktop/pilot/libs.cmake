# The Pocket's scripts, inside the program; and Windows' own list of what is plugged in.
foreach(s "FUNCTIONS/hover.lua;kHoverLua" "TOOLS/HoverWhoop.lua;kHoverToolLua")
  list(GET s 0 file)
  list(GET s 1 name)
  desk_embed(desk_pilot ${CMAKE_CURRENT_SOURCE_DIR}/pocket/SCRIPTS/${file} pilot/scripts.h ${name})
endforeach()
if(WIN32)
  target_link_libraries(desk_pilot PUBLIC setupapi advapi32)
endif()
