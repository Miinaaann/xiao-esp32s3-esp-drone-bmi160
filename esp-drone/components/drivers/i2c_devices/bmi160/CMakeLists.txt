idf_component_register(SRCS "bmi160_drv.c"
                       INCLUDE_DIRS "include"
                       REQUIRES i2c_bus
                       PRIV_REQUIRES config)
