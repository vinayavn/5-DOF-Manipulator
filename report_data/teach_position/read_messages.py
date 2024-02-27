import sqlite3

# 替换为你的.db3文件路径
db_path = 'rosbag2_2024_01_19-17_27_52_0.db3'

# 连接到SQLite数据库
conn = sqlite3.connect(db_path)

# 创建一个Cursor对象
cur = conn.cursor()

# 查询topics表
cur.execute("SELECT * FROM topics")

# 获取查询结果
topics = cur.fetchall()

# 打印每个主题的详细信息
for topic in topics:
    print(f"ID: {topic[0]}, Name: {topic[1]}, Type: {topic[2]}, Serialization Format: {topic[3]}, Offered QoS Profiles: {topic[4]}")

# 关闭数据库连接
conn.close()
