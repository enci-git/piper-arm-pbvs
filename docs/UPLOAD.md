# 上传GitHub
先阅读THIRD_PARTY.md，选择新增代码许可证。
创建空仓库，不预建README/gitignore。
本目录会初始化git并暂存，但没有提交、远程或推送。在本目录执行：

    git status --short
    git config user.name "你的名字"
    git config user.email "你的邮箱"
    git commit -m "Initial project release"
    git branch -M main
    git remote add origin https://github.com/你的账号/你的仓库.git
    git push -u origin main

使用自己的SSH密钥或令牌，不提交任何密码、私钥、令牌。
网页上传ZIP：先解压后上传内部内容。

下载的ZIP不含.git；解压后若用git上传，先执行git init。
