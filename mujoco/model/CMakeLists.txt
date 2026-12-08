# Only the simulated cart: description/urdf/Cart.urdf, the controller's own model, keeps
# its mass. Empty keeps Cart.xml's, which mc_mjlab and the testing harnesses read and edit.
set(MUJOCO_CART_MASS "" CACHE STRING "Mass [kg] of the cart mc_mujoco simulates (empty: Cart.xml's own)")

# Writes Cart.xml with MUJOCO_CART_MASS to the build tree and returns its path in OUT.
function(configure_cart_model SOURCE OUT)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SOURCE})
  file(READ ${SOURCE} CART_XML)
  string(REGEX MATCHALL "mass=\"[^\"]*\"" MASS_ATTRIBUTES "${CART_XML}")
  list(LENGTH MASS_ATTRIBUTES MASS_COUNT)
  if(NOT MASS_COUNT EQUAL 1)
    message(FATAL_ERROR "${SOURCE} has ${MASS_COUNT} mass attributes, expected exactly 1")
  endif()

  set(MODEL ${SOURCE})
  if(NOT MUJOCO_CART_MASS STREQUAL "")
    if(NOT MUJOCO_CART_MASS MATCHES "^[0-9]*\\.?[0-9]+$" OR MUJOCO_CART_MASS MATCHES "^0*\\.?0*$")
      message(FATAL_ERROR "MUJOCO_CART_MASS must be a positive number of kg, got '${MUJOCO_CART_MASS}'")
    endif()
    string(REGEX REPLACE "mass=\"[^\"]*\"" "mass=\"${MUJOCO_CART_MASS}\"" CART_XML "${CART_XML}")
    set(MODEL ${CMAKE_CURRENT_BINARY_DIR}/Cart.xml)
    file(WRITE ${MODEL} "${CART_XML}")
  endif()

  string(REGEX MATCH "mass=\"([^\"]*)\"" _ "${CART_XML}")
  message("-- MuJoCo cart mass: ${CMAKE_MATCH_1} kg")
  set(${OUT} ${MODEL} PARENT_SCOPE)
endfunction()

file(GLOB MODEL_NAME_LIST ${CMAKE_CURRENT_SOURCE_DIR}/*.xml)

foreach(MODEL_NAME IN LISTS MODEL_NAME_LIST)
  get_filename_component(MODEL_NAME ${MODEL_NAME} NAME_WE)
  set(MODEL_FILE ${CMAKE_CURRENT_SOURCE_DIR}/${MODEL_NAME}.xml)
  if(MODEL_NAME STREQUAL "Cart")
    configure_cart_model(${MODEL_FILE} MODEL_FILE)
  endif()
  file(WRITE
    ${CMAKE_CURRENT_BINARY_DIR}/${MODEL_NAME}.yaml
    "xmlModelPath: ${MC_MUJOCO_MODEL_DIR}/${MODEL_NAME}.xml"
  )
  if(DEFINED CATKIN_DEVEL_PREFIX)
    configure_file(${MODEL_FILE}
      ${MC_MUJOCO_MODEL_DIR}/${MODEL_NAME}.xml
      COPYONLY
    )
    configure_file(${CMAKE_CURRENT_BINARY_DIR}/${MODEL_NAME}.yaml
      ${MC_MUJOCO_MODEL_DIR}/${MODEL_NAME}.yaml
      COPYONLY
    )
  else()
    install(FILES
      ${MODEL_FILE}
      ${CMAKE_CURRENT_BINARY_DIR}/${MODEL_NAME}.yaml
      DESTINATION
      ${MC_MUJOCO_MODEL_DIR}
    )
  endif()
endforeach()
