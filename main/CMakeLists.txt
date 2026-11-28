idf_component_register(SRCS "test.cpp" "main.cpp" "bench_controller.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES config comms motors control sensors telem protocol cli)
