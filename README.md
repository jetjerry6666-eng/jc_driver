# How to compile

​	compile by using the following command:

```shell
./tools/build_tests.sh target=xxx
```

​	`xxx` means which project you want to compile, all targets could be include in tests directory.

​	Generally we select motor_test target:

```shell
./tools/build_tests.sh target=motor_test
```



# How to run

​	run by using the following command:

```shell
./build/tests/motor_test/motor_test
```

​

# QA

+ Could Not find read-line

```shell
sudo apt install libreadline-dev
```

+ Could NOT find Boost (missing: Boost_INCLUDE_DIR)

```shell
sudo apt-get install libboost-all-dev
```

